#include "chrononmotion/extras/curves/CatmullRomCurve3.hpp"
#include "chrononmotion/extras/curves/CubicBezierCurve3.hpp"
#include "chrononmotion/extras/curves/LineCurve.hpp"
#include "chrononmotion/extras/curves/QuadraticBezierCurve3.hpp"
#include "chrononmotion/math/Matrix3.hpp"
#include "chrononmotion/motion/RigBaking.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <tuple>
#include <type_traits>

namespace chrononmotion::motion {
    struct RigProgramEvaluator::BakeCacheState {
        std::mutex mutex{};
        std::shared_ptr<const BakedRigProgram> result{};
        std::uint64_t fingerprint{0};
        std::uint64_t hits{0};
        std::uint64_t misses{0};
    };
    namespace {
        constexpr std::size_t sampleBudget = 1000000;
        template<class T> std::size_t findId(const std::vector<T>& values, std::uint32_t id) {
            const auto it = std::find_if(values.begin(), values.end(), [id](const T& value) { return value.id == id; });
            if (it == values.end()) throw std::invalid_argument("RigProgram: missing reference");
            return static_cast<std::size_t>(it - values.begin());
        }
        template<class T> void uniqueIds(std::vector<T>& values) {
            std::sort(values.begin(), values.end(), [](const T& a, const T& b) { return a.id < b.id; });
            for (std::size_t i = 0; i < values.size(); ++i)
                if (!values[i].id || (i && values[i].id == values[i - 1].id))
                    throw std::invalid_argument("RigProgram: duplicate or zero operator ID");
        }
        template<class T> void validateTrack(const Track<T>& track) {
            if (!track.modifiers().empty() || track.keys().size() > sampleBudget)
                throw std::invalid_argument("RigProgram: tracks must be bounded and self-contained");
            float previous = -1.f;
            for (const auto& key : track.keys()) {
                if (!std::isfinite(key.time) || key.time < 0.f || key.time <= previous)
                    throw std::invalid_argument("RigProgram: invalid track time");
                previous = key.time;
                if constexpr (std::is_same_v<T, float>) {
                    if (!std::isfinite(key.value)) throw std::invalid_argument("RigProgram: nonfinite track value");
                } else if constexpr (std::is_same_v<T, Vector3>) {
                    if (!std::isfinite(key.value.x) || !std::isfinite(key.value.y) || !std::isfinite(key.value.z))
                        throw std::invalid_argument("RigProgram: nonfinite track vector");
                } else {
                    if (!std::isfinite(key.value.lengthSq()) || std::abs(key.value.lengthSq() - 1.f) > 1e-4f)
                        throw std::invalid_argument("RigProgram: invalid track quaternion");
                }
            }
        }
        RigPose locals(const RigEvaluation& evaluation) {
            RigPose pose;
            for (std::size_t i = 0; i < evaluation.ids.size(); ++i) pose.push_back({evaluation.ids[i], evaluation.local[i]});
            return pose;
        }
        void validateBakeRange(int firstFrame, int lastFrame, float fps) {
            if (firstFrame < 0 || lastFrame < firstFrame || !std::isfinite(fps) || fps <= 0.f ||
                lastFrame == std::numeric_limits<int>::max())
                throw std::invalid_argument("RigProgram: invalid bake range");
        }
        struct Hash {
            std::uint64_t value{14695981039346656037ULL};
            void integer(std::uint64_t x) {
                for (unsigned byte = 0; byte < 8; ++byte) { value ^= (x >> (byte * 8U)) & 255U; value *= 1099511628211ULL; }
            }
            void number(float x) {
                if (!std::isfinite(x)) throw std::invalid_argument("RigProgram: nonfinite signature input");
                integer(std::bit_cast<std::uint32_t>(x));
            }
            void vector(const Vector3& v) { number(v.x); number(v.y); number(v.z); }
            void quaternion(const Quaternion& q) { number(q.x); number(q.y); number(q.z); number(q.w); }
            void transform(const Transform& t) {
                vector(t.position); vector(t.anchor); vector(t.scale); vector(t.rotation); quaternion(t.orientation); number(t.opacity);
            }
            template<class T> void track(const Track<T>& t) {
                integer(t.keys().size());
                for (const auto& key : t.keys()) {
                    number(key.time);
                    if constexpr (std::is_same_v<T, float>) number(key.value);
                    else if constexpr (std::is_same_v<T, Vector3>) vector(key.value);
                    else quaternion(key.value);
                    integer(key.discrete ? 1 : 0);
                    integer(key.cubicSpline ? 1 : 0);
                    if (key.cubicSpline) {
                        if constexpr (std::is_same_v<T, float>) { number(key.inTangent); number(key.outTangent); }
                        else if constexpr (std::is_same_v<T, Vector3>) { vector(key.inTangent); vector(key.outTangent); }
                        else { quaternion(key.inTangent); quaternion(key.outTangent); }
                    }
                }
            }
            void boolean(bool value) { integer(value ? 1 : 0); }
            template<class T, class F>
            void idOrdered(const std::vector<T>& values, F&& emit) {
                std::vector<std::size_t> order(values.size());
                for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
                std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                    return values[a].id < values[b].id;
                });
                integer(values.size());
                for (const auto index : order) emit(values[index]);
            }
            void matrix(const Matrix4& m) {
                for (const float value : m.elements) number(value);
            }
            void path(const std::shared_ptr<MotionPath>& p) {
                if (!p) {
                    integer(0);
                    return;
                }
                integer(1);
                boolean(p->closed());
                const auto& curve = p->curve();
                if (const auto* line = dynamic_cast<const LineCurve3*>(&curve)) {
                    integer(1);
                    vector(line->v1);
                    vector(line->v2);
                    return;
                }
                if (const auto* cubic = dynamic_cast<const CubicBezierCurve3*>(&curve)) {
                    integer(2);
                    vector(cubic->v0);
                    vector(cubic->v1);
                    vector(cubic->v2);
                    vector(cubic->v3);
                    return;
                }
                if (const auto* quadratic = dynamic_cast<const QuadraticBezierCurve3*>(&curve)) {
                    integer(3);
                    vector(quadratic->v0);
                    vector(quadratic->v1);
                    vector(quadratic->v2);
                    return;
                }
                if (const auto* catmull = dynamic_cast<const CatmullRomCurve3*>(&curve)) {
                    integer(4);
                    integer(catmull->points.size());
                    for (const auto& point : catmull->points) vector(point);
                    boolean(catmull->closed);
                    integer(static_cast<std::uint64_t>(catmull->curveType));
                    number(catmull->tension);
                    return;
                }
                // A custom Curve3 has no introspectable control points. Sample it
                // deterministically instead of trusting a pointer address.
                integer(5);
                for (unsigned i = 0; i <= 64; ++i) {
                    Vector3 point;
                    curve.getPoint(static_cast<float>(i) / 64.f, point);
                    vector(point);
                }
            }
            void constraint(const ConstraintSpec& c) {
                integer(static_cast<std::uint64_t>(c.kind));
                integer(c.targetId);
                path(c.path);
                vector(c.axis);
                number(c.distance);
                number(c.amount);
                number(c.progress);
                boolean(c.orientToPath);
                vector(c.minimum);
                vector(c.maximum);
                number(c.restLength);
                number(c.damping);
                number(c.roll);
                vector(c.surfaceNormal);
                vector(c.surfaceOffset);
                if (c.amountTrack) {
                    integer(1);
                    track(*c.amountTrack);
                } else
                    integer(0);
            }
            void node(const RigNode& n) {
                integer(n.id);
                integer(n.parent);
                integer(static_cast<std::uint64_t>(n.kind));
                transform(n.bind);
                transform(n.rest);
                number(n.length);
                vector(n.primaryAxis);
                integer(n.dependencies.size());
                for (const auto id : n.dependencies) integer(id);
                integer(n.layerId);
                integer(n.constraints.size());
                for (const auto& c : n.constraints) constraint(c);
            }
            void deformer(const RigDeformer& d) {
                integer(static_cast<std::uint64_t>(d.kind));
                number(d.amount);
                number(d.strength);
                number(d.wavelength);
                number(d.phase);
                vector(d.origin);
                integer(d.seed);
                integer(d.lattice.columns);
                integer(d.lattice.rows);
                vector(d.lattice.minimum);
                vector(d.lattice.maximum);
                integer(d.lattice.offsets.size());
                for (const auto& offset : d.lattice.offsets) vector(offset);
                integer(d.pins.size());
                for (const auto& pin : d.pins) {
                    integer(static_cast<std::uint64_t>(pin.kind));
                    vector(pin.rest);
                    vector(pin.target);
                    quaternion(pin.rotation);
                    vector(pin.scale);
                    number(pin.radius);
                    number(pin.weight);
                }
                path(d.path);
            }
            void geometry(const RigGeometryBinding& g) {
                integer(g.id);
                integer(g.rigidNode);
                integer(g.source.size());
                for (const auto& point : g.source) vector(point);
                integer(g.sourceNormals.size());
                for (const auto& normal : g.sourceNormals) vector(normal);
                integer(g.morphs.size());
                for (const auto& morph : g.morphs) {
                    number(morph.weight);
                    integer(morph.positions.size());
                    for (const auto& position : morph.positions) vector(position);
                    integer(morph.normals.size());
                    for (const auto& normal : morph.normals) vector(normal);
                }
                integer(g.morphTracks.size());
                for (const auto& t : g.morphTracks) track(t);
                integer(g.skin.size());
                for (const auto& vertex : g.skin) {
                    for (const auto joint : vertex.joints) integer(joint);
                    for (const auto weight : vertex.weights) number(weight);
                }
                integer(g.inverseBinds.size());
                for (const auto& bind : g.inverseBinds) {
                    integer(bind.joint);
                    matrix(bind.inverseBind);
                }
                integer(g.indices.size());
                for (const auto index : g.indices) integer(index);
                integer(g.deformers.operators.size());
                for (const auto& op : g.deformers.operators) deformer(op);
            }
            void pose(const RigPose& p) {
                integer(p.size());
                for (const auto& value : p) {
                    integer(value.id);
                    transform(value.local);
                }
            }
            void program(const RigProgram& p) {
                integer(p.graph.nodes.size());
                for (const auto& n : p.graph.nodes) node(n);

                integer(p.drivers.controllers.size());
                for (const auto& c : p.drivers.controllers) {
                    integer(c.id);
                    integer(static_cast<std::uint64_t>(c.kind));
                    vector(c.neutral);
                    vector(c.minimum);
                    vector(c.maximum);
                }
                integer(p.drivers.nodes.size());
                for (const auto& d : p.drivers.nodes) {
                    integer(d.id);
                    integer(static_cast<std::uint64_t>(d.kind));
                    integer(d.inputs[0]);
                    integer(d.inputs[1]);
                    integer(d.controller);
                    integer(d.component);
                    integer(d.first);
                    integer(d.second);
                    number(d.value);
                    number(d.inMin);
                    number(d.inMax);
                    number(d.outMin);
                    number(d.outMax);
                    integer(d.seed);
                    track(d.track);
                }
                integer(p.drivers.outputs.size());
                for (const auto& o : p.drivers.outputs) {
                    integer(o.driver);
                    integer(o.target);
                    integer(static_cast<std::uint64_t>(o.property));
                    integer(o.component);
                }

                idOrdered(p.animation, [&](const RigAnimatedNode& a) {
                    integer(a.id);
                    track(a.tracks.position);
                    track(a.tracks.anchor);
                    track(a.tracks.rotation);
                    track(a.tracks.scale);
                    track(a.tracks.orientation);
                    track(a.tracks.opacity);
                });

                integer(p.spaces.size());
                for (const auto& s : p.spaces) {
                    integer(s.node);
                    integer(s.spaces.size());
                    for (const auto id : s.spaces) integer(id);
                    integer(s.switches.size());
                    for (const auto& point : s.switches) {
                        number(point.seconds);
                        integer(point.activeSpace);
                    }
                    boolean(s.preserveWorldTransform);
                }

                integer(p.poses.size());
                for (const auto& layer : p.poses) {
                    pose(layer.pose);
                    integer(static_cast<std::uint64_t>(layer.mode));
                    number(layer.weight);
                    integer(layer.mask.size());
                    for (const auto id : layer.mask) integer(id);
                }

                idOrdered(p.ik, [&](const RigScheduledIK& ik) {
                    integer(ik.id);
                    integer(ik.chain.joints.size());
                    for (const auto id : ik.chain.joints) integer(id);
                    vector(ik.chain.target);
                    vector(ik.chain.pole);
                    number(ik.chain.amount);
                    integer(ik.chain.iterations);
                    number(ik.chain.tolerance);
                    integer(static_cast<std::uint64_t>(ik.chain.solver));
                    number(ik.chain.twist);
                    number(ik.chain.minMidAngle);
                    number(ik.chain.maxMidAngle);
                    integer(ik.targetNode);
                    integer(ik.poleNode);
                    track(ik.target);
                    track(ik.pole);
                    track(ik.amount);
                });

                idOrdered(p.geometry, [&](const RigGeometryBinding& g) { geometry(g); });

                integer(p.weights.size());
                for (const auto& w : p.weights) {
                    integer(w.source);
                    integer(static_cast<std::uint64_t>(w.kind));
                    integer(w.target);
                    integer(w.component);
                }

                integer(p.secondaryFirstFrame);
                number(p.secondaryFps);
                integer(p.secondary.size());
                for (const auto& sample : p.secondary) pose(sample);
            }
        };
    }
    std::uint64_t rigFrameSignature(const RigProgramFrame& frame) {
        Hash hash;
        if (frame.pose.ids.size() != frame.pose.local.size() || frame.pose.ids.size() != frame.pose.world.size())
            throw std::invalid_argument("RigProgram: invalid signature pose");
        hash.integer(frame.pose.ids.size());
        for (std::size_t i = 0; i < frame.pose.ids.size(); ++i) {
            hash.integer(frame.pose.ids[i]); hash.transform(frame.pose.local[i]);
            for (const float value : frame.pose.world[i].elements) hash.number(value);
        }
        hash.integer(frame.geometry.size());
        for (const auto& geometry : frame.geometry) {
            hash.integer(geometry.id); hash.integer(geometry.positions.size());
            for (const auto& position : geometry.positions) hash.vector(position);
            hash.integer(geometry.normals.size());
            for (const auto& normal : geometry.normals) hash.vector(normal);
        }
        return hash.value;
    }

    std::uint64_t rigProgramInputFingerprint(const RigProgram& program,
                                             int firstFrame, int lastFrame, float fps) {
        validateBakeRange(firstFrame, lastFrame, fps);
        Hash hash;
        hash.integer(static_cast<std::uint64_t>(firstFrame));
        hash.integer(static_cast<std::uint64_t>(lastFrame));
        hash.number(fps);
        hash.program(program);
        return hash.value;
    }

    RigProgramEvaluator::RigProgramEvaluator(const RigProgram& program)
        : program_(program), rig_(program.graph.compile()), raw_(rig_.withoutConstraints()),
          drivers_(raw_, program.drivers), bakeCache_(std::make_shared<BakeCacheState>()) {
        if (program_.ik.size() > 256 || program_.geometry.size() > 10000 || program_.weights.size() > 10000 ||
            program_.poses.size() > 1024 || program_.animation.size() > raw_.nodes().size())
            throw std::invalid_argument("RigProgram: operator budget exceeded");
        uniqueIds(program_.ik); uniqueIds(program_.geometry); uniqueIds(program_.animation);
        for (const auto& node : program_.animation) {
            animationNodes_.push_back(findId(raw_.nodes(), node.id));
            validateTrack(node.tracks.position); validateTrack(node.tracks.anchor); validateTrack(node.tracks.rotation);
            validateTrack(node.tracks.scale); validateTrack(node.tracks.orientation); validateTrack(node.tracks.opacity);
            // Check complete poses at every keyed time, not just at frame zero.
            Layer layer; layer.transform = raw_.nodes()[findId(raw_.nodes(), node.id)].rest; layer.tracks = node.tracks;
            const auto check = [&](const auto& track) {
                for (const auto& key : track.keys()) (void) raw_.evaluateFK(RigPose{{node.id, layer.sample(key.time)}});
            };
            check(node.tracks.position); check(node.tracks.anchor); check(node.tracks.rotation);
            check(node.tracks.scale); check(node.tracks.orientation); check(node.tracks.opacity);
        }
        std::set<RigNodeId> writtenIK;
        for (const auto& ik : program_.ik) {
            validateTrack(ik.target); validateTrack(ik.pole); validateTrack(ik.amount);
            for (const auto& key : ik.amount.keys()) if (key.value < 0.f || key.value > 1.f)
                throw std::invalid_argument("RigProgram: invalid IK weight track");
            ikTargets_.push_back(ik.targetNode ? findId(raw_.nodes(), ik.targetNode) : raw_.nodes().size());
            ikPoles_.push_back(ik.poleNode ? findId(raw_.nodes(), ik.poleNode) : raw_.nodes().size());
            if (ik.targetNode && !ik.target.empty()) throw std::invalid_argument("RigProgram: ambiguous IK target");
            if (ik.poleNode && !ik.pole.empty()) throw std::invalid_argument("RigProgram: ambiguous IK pole");
            for (const auto id : ik.chain.joints) {
                if (id == ik.targetNode || id == ik.poleNode || !writtenIK.insert(id).second)
                    throw std::invalid_argument("RigProgram: overlapping or feedback IK chains");
            }
            (void) raw_.solveIK(ik.chain);
        }
        // IK controls cannot depend on a solved chain through their hierarchy.
        for (const auto& ik : program_.ik) for (auto id : {ik.targetNode, ik.poleNode}) {
            while (id) {
                if (writtenIK.contains(id)) throw std::invalid_argument("RigProgram: IK control feedback");
                id = raw_.nodes()[findId(raw_.nodes(), id)].parent;
            }
        }
        std::size_t vertices = 0;
        for (const auto& geometry : program_.geometry) {
            if (geometry.source.size() > sampleBudget - vertices) throw std::invalid_argument("RigProgram: geometry budget exceeded");
            vertices += geometry.source.size();
            if (geometry.morphTracks.size() > geometry.morphs.size()) throw std::invalid_argument("RigProgram: morph track topology mismatch");
            for (const auto& track : geometry.morphTracks) {
                validateTrack(track);
                for (const auto& key : track.keys()) if (key.value < 0.f || key.value > 1.f)
                    throw std::invalid_argument("RigProgram: invalid morph weight track");
            }
            if (geometry.rigidNode) (void) findId(raw_.nodes(), geometry.rigidNode);
            if (geometry.rigidNode && !geometry.skin.empty()) throw std::invalid_argument("RigProgram: rigid and skin binding conflict");
            if (geometry.indices.size() > sampleBudget * 3 || geometry.indices.size() % 3)
                throw std::invalid_argument("RigProgram: invalid triangle index budget");
            for (const auto index : geometry.indices) if (index >= geometry.source.size())
                throw std::invalid_argument("RigProgram: triangle index out of range");
            if (geometry.skin.empty() && !geometry.inverseBinds.empty())
                throw std::invalid_argument("RigProgram: inverse binds require skin");
            const auto morphed = mixRigMorphs(geometry.source, geometry.morphs);
            (void) geometry.deformers.evaluate(morphed);
            if (!geometry.skin.empty()) (void) skinRigGeometry(raw_, raw_.bindPose(), geometry.source, geometry.skin, geometry.inverseBinds);
        }
        std::set<std::tuple<RigWeightKind, std::uint32_t, unsigned>> weights;
        for (const auto& binding : program_.weights) {
            const auto source = findId(raw_.nodes(), binding.source);
            if (raw_.nodes()[source].kind != RigNodeKind::Controller ||
                !weights.emplace(binding.kind, binding.target, binding.component).second)
                throw std::invalid_argument("RigProgram: invalid or ambiguous weight binding");
            std::size_t target = 0;
            switch (binding.kind) {
                case RigWeightKind::IK:
                    target = findId(program_.ik, binding.target);
                    if (!program_.ik[target].amount.empty() || binding.component != 0)
                        throw std::invalid_argument("RigProgram: ambiguous IK weight authority");
                    break;
                case RigWeightKind::Constraint:
                    target = findId(rig_.nodes(), binding.target);
                    if (binding.component >= rig_.nodes()[target].constraints.size())
                        throw std::invalid_argument("RigProgram: missing constraint weight target");
                    break;
                case RigWeightKind::Deformer:
                    target = findId(program_.geometry, binding.target);
                    if (binding.component >= program_.geometry[target].deformers.operators.size())
                        throw std::invalid_argument("RigProgram: missing deformer weight target");
                    break;
                case RigWeightKind::Morph:
                    target = findId(program_.geometry, binding.target);
                    if (binding.component < program_.geometry[target].morphTracks.size() &&
                        !program_.geometry[target].morphTracks[binding.component].empty())
                        throw std::invalid_argument("RigProgram: ambiguous morph weight authority");
                    if (binding.component >= program_.geometry[target].morphs.size())
                        throw std::invalid_argument("RigProgram: missing morph weight target");
                    break;
                case RigWeightKind::Pose:
                    target = binding.target;
                    if (binding.component != 0 || binding.target >= program_.poses.size()) throw std::invalid_argument("RigProgram: missing pose weight target");
                    break;
                default: throw std::invalid_argument("RigProgram: unknown weight kind");
            }
            weights_.push_back({source, target, binding.kind, binding.component});
        }
        (void) mixRigPoses(raw_, {}, program_.poses);
        if (!std::isfinite(program_.secondaryFps) || program_.secondaryFps <= 0.f || program_.secondaryFirstFrame < 0 ||
            program_.secondary.size() > sampleBudget / std::max<std::size_t>(1, raw_.nodes().size()))
            throw std::invalid_argument("RigProgram: invalid secondary sample budget");
        for (const auto& pose : program_.secondary) {
            (void) raw_.evaluateFK(pose);
            secondaryNodes_.emplace_back();
            for (const auto& value : pose) secondaryNodes_.back().push_back(findId(raw_.nodes(), value.id));
        }
        // Validates space references/events/cycles at authoring time.
        if (!program_.spaces.empty()) (void) evaluateRigSpaces(raw_, program_.animation, program_.spaces, 0.f);
        (void) evaluate(program_.secondary.empty() ? 0 : program_.secondaryFirstFrame,
                        program_.secondary.empty() ? 60.f : program_.secondaryFps);
    }

    RigProgramFrame RigProgramEvaluator::evaluate(int frame, float fps, std::span<const RigControllerValue> controls) const {
        return evaluateWithSignature(frame, fps, controls, nullptr);
    }

    RigProgramFrame RigProgramEvaluator::evaluateWithSignature(
        int frame, float fps, std::span<const RigControllerValue> controls,
        std::uint64_t* outSignature) const {
        if (frame < 0 || !std::isfinite(fps) || fps <= 0.f)
            throw std::invalid_argument("RigProgram: invalid frame time");
        const float seconds = static_cast<float>(frame) / fps;
        if (!std::isfinite(seconds)) throw std::invalid_argument("RigProgram: time overflow");
        RigPose pose;
        if (!program_.spaces.empty()) pose = evaluateRigSpaces(raw_, program_.animation, program_.spaces, seconds);
        else {
            for (std::size_t i = 0; i < program_.animation.size(); ++i) {
                const auto& animated = program_.animation[i];
                Layer layer; layer.transform = raw_.nodes()[animationNodes_[i]].rest; layer.tracks = animated.tracks;
                pose.push_back({animated.id, layer.sample(seconds)});
            }
        }
        pose = drivers_.evaluate(seconds, controls, pose);
        auto layers = program_.poses;
        auto ik = program_.ik;
        std::vector<std::vector<float>> morphWeights(program_.geometry.size());
        std::vector<std::vector<float>> deformerAmounts(program_.geometry.size());
        for (std::size_t geometryIndex = 0; geometryIndex < program_.geometry.size(); ++geometryIndex) {
            const auto& binding = program_.geometry[geometryIndex];
            auto& weights = morphWeights[geometryIndex];
            weights.reserve(binding.morphs.size());
            for (std::size_t i = 0; i < binding.morphs.size(); ++i) {
                const float weight = i < binding.morphTracks.size() && !binding.morphTracks[i].empty()
                    ? binding.morphTracks[i].sample(seconds) : binding.morphs[i].weight;
                weights.push_back(weight);
            }
            auto& amounts = deformerAmounts[geometryIndex];
            amounts.reserve(binding.deformers.operators.size());
            for (const auto& op : binding.deformers.operators) amounts.push_back(op.amount);
        }
        std::vector<RigConstraintWeight> constraintWeights;
        for (const auto& binding : weights_) {
            const float weight = std::clamp(pose[binding.source].local.position.x, 0.f, 1.f);
            switch (binding.kind) {
                case RigWeightKind::IK: ik[binding.target].chain.amount = weight; break;
                case RigWeightKind::Pose: layers[binding.target].weight = weight; break;
                case RigWeightKind::Deformer: deformerAmounts[binding.target][binding.component] = weight; break;
                case RigWeightKind::Morph: morphWeights[binding.target][binding.component] = weight; break;
                case RigWeightKind::Constraint:
                    constraintWeights.push_back({raw_.nodes()[binding.target].id, binding.component, weight});
                    break;
            }
        }
        pose = mixRigPoses(raw_, pose, layers);
        for (std::size_t i = 0; i < ik.size(); ++i) {
            auto& solver = ik[i];
            const auto input = raw_.evaluateFK(pose);
            if (solver.targetNode) solver.chain.target.setFromMatrixPosition(input.world[ikTargets_[i]]);
            else if (!solver.target.empty()) solver.chain.target = solver.target.sample(seconds);
            if (solver.poleNode) solver.chain.pole.setFromMatrixPosition(input.world[ikPoles_[i]]);
            else if (!solver.pole.empty()) solver.chain.pole = solver.pole.sample(seconds);
            if (!solver.amount.empty()) solver.chain.amount = solver.amount.sample(seconds);
            pose = raw_.solveIK(solver.chain, pose);
        }
        RigProgramFrame output;
        output.pose = rig_.evaluateAt(seconds, pose, constraintWeights);
        if (!program_.secondary.empty()) {
            if (fps != program_.secondaryFps || frame < program_.secondaryFirstFrame ||
                static_cast<std::size_t>(frame - program_.secondaryFirstFrame) >= program_.secondary.size())
                throw std::invalid_argument("RigProgram: secondary sample outside baked range");
            pose = locals(output.pose);
            const auto sample = static_cast<std::size_t>(frame - program_.secondaryFirstFrame);
            for (std::size_t i = 0; i < program_.secondary[sample].size(); ++i)
                pose[secondaryNodes_[sample][i]].local = program_.secondary[sample][i].local;
            output.pose = raw_.evaluateFK(pose);
        }
        for (std::size_t geometryIndex = 0; geometryIndex < program_.geometry.size(); ++geometryIndex) {
            const auto& binding = program_.geometry[geometryIndex];
            auto positions = mixRigMorphs(binding.source, binding.morphs, morphWeights[geometryIndex]);
            positions = binding.deformers.evaluate(positions, deformerAmounts[geometryIndex]);
            if (!binding.skin.empty()) positions = skinRigGeometry(raw_, output.pose, positions, binding.skin, binding.inverseBinds);
            else if (binding.rigidNode) for (auto& point : positions) point = output.pose.localToWorld(binding.rigidNode, point);
            auto normals = mixRigMorphNormals(binding.sourceNormals, binding.morphs,
                                              morphWeights[geometryIndex]);
            if (!normals.empty()) {
                if (!binding.deformers.operators.empty())
                    throw std::invalid_argument("RigProgram: normal attributes with nonlinear deformers are unsupported");
                if (!binding.skin.empty()) {
                    normals = skinRigNormals(raw_, output.pose, normals, binding.skin, binding.inverseBinds);
                } else if (binding.rigidNode) {
                    Matrix3 normalMatrix;
                    normalMatrix.getNormalMatrix(output.pose.world[output.pose.index(binding.rigidNode)]);
                    for (auto& normal : normals) normal.applyMatrix3(normalMatrix).normalize();
                }
            }
            output.geometry.push_back({binding.id, std::move(positions), std::move(normals)});
        }
        const auto signature = rigFrameSignature(output); // Also validates every emitted float.
        if (outSignature != nullptr) *outSignature = signature;
        return output;
    }

    BakedRigProgram RigProgramEvaluator::bakeUncached(int firstFrame, int lastFrame, float fps) const {
        const auto count = static_cast<std::uint64_t>(lastFrame) - firstFrame + 1;
        BakedRigProgram result;
        std::vector<RigPose> poses;
        Hash signature;
        signature.integer(firstFrame); signature.integer(lastFrame); signature.number(fps);
        for (std::uint64_t offset = 0; offset < count; ++offset) {
            std::uint64_t frameSignature = 0;
            result.frames.push_back(evaluateWithSignature(
                firstFrame + static_cast<int>(offset), fps, {}, &frameSignature));
            poses.push_back(locals(result.frames.back().pose));
            signature.integer(frameSignature);
        }
        result.transforms = raw_.bake(poses, firstFrame, fps);
        for (const auto& node : result.transforms.nodes) {
            signature.integer(node.id); signature.integer(node.layerId);
            signature.track(node.tracks.position); signature.track(node.tracks.anchor); signature.track(node.tracks.rotation);
            signature.track(node.tracks.orientation); signature.track(node.tracks.scale); signature.track(node.tracks.opacity);
        }
        result.signature = signature.value;
        return result;
    }

    std::shared_ptr<const BakedRigProgram> RigProgramEvaluator::bakeShared(
            int firstFrame, int lastFrame, float fps) const {
        validateBakeRange(firstFrame, lastFrame, fps);
        const auto count = static_cast<std::uint64_t>(lastFrame) - firstFrame + 1;
        std::size_t samples = raw_.nodes().size();
        for (const auto& geometry : program_.geometry) samples += geometry.source.size();
        if (count > sampleBudget / std::max<std::size_t>(1, samples))
            throw std::invalid_argument("RigProgram: bake sample budget exceeded");
        const auto fingerprint = rigProgramInputFingerprint(program_, firstFrame, lastFrame, fps);
        auto& cache = *bakeCache_;
        std::lock_guard<std::mutex> lock(cache.mutex);
        if (cache.result && cache.fingerprint == fingerprint) {
            ++cache.hits;
            return cache.result;
        }
        ++cache.misses;
        auto result = std::make_shared<BakedRigProgram>(bakeUncached(firstFrame, lastFrame, fps));
        result->inputFingerprint = fingerprint;
        cache.result = result;
        cache.fingerprint = fingerprint;
        return result;
    }

    BakedRigProgram RigProgramEvaluator::bake(int firstFrame, int lastFrame, float fps) const {
        return *bakeShared(firstFrame, lastFrame, fps);
    }

    std::uint64_t RigProgramEvaluator::bakeInputFingerprint(
            int firstFrame, int lastFrame, float fps) const {
        return rigProgramInputFingerprint(program_, firstFrame, lastFrame, fps);
    }

    RigBakeCacheStats RigProgramEvaluator::bakeCacheStats() const {
        auto& cache = *bakeCache_;
        std::lock_guard<std::mutex> lock(cache.mutex);
        return {cache.hits, cache.misses};
    }

    void RigProgramEvaluator::clearBakeCache() const {
        auto& cache = *bakeCache_;
        std::lock_guard<std::mutex> lock(cache.mutex);
        cache.result.reset();
        cache.fingerprint = 0;
        cache.hits = 0;
        cache.misses = 0;
    }
}
