#include "PhysicsEngine.h"
#include <algorithm>

namespace cme::physics {

// ---------------- Quat / AABB / massa ----------------

Quat Quat::fromEuler(double p, double y, double r) {
    constexpr double d2r = 3.14159265358979323846 / 180.0;
    p *= d2r * 0.5; y *= d2r * 0.5; r *= d2r * 0.5;
    const Quat qy{std::cos(y), 0, std::sin(y), 0};
    const Quat qp{std::cos(p), std::sin(p), 0, 0};
    const Quat qr{std::cos(r), 0, 0, std::sin(r)};
    return qy * qp * qr;
}

Quat Quat::operator*(const Quat& o) const {
    return {
        w * o.w - x * o.x - y * o.y - z * o.z,
        w * o.x + x * o.w + y * o.z - z * o.y,
        w * o.y - x * o.z + y * o.w + z * o.x,
        w * o.z + x * o.y - y * o.x + z * o.w,
    };
}

Vec3 Quat::rotate(const Vec3& v) const {
    const Quat qv{0, v.x, v.y, v.z};
    const Quat r = (*this) * qv * conjugate();
    return {r.x, r.y, r.z};
}

bool AABB::intersects(const AABB& o) const {
    return min.x <= o.max.x && max.x >= o.min.x &&
           min.y <= o.max.y && max.y >= o.min.y &&
           min.z <= o.max.z && max.z >= o.min.z;
}

double massForBlock(const std::string& id) {
    static const std::unordered_map<std::string, double> table = {
        {"minecraft:dirt", 1.0}, {"minecraft:grass_block", 1.0},
        {"minecraft:stone", 2.0}, {"minecraft:cobblestone", 2.0},
        {"minecraft:iron_block", 9.0}, {"minecraft:gold_block", 19.0},
        {"minecraft:oak_planks", 0.5}, {"minecraft:glass", 0.5},
    };
    auto it = table.find(id);
    return it != table.end() ? it->second : 1.0;
}

// ---------------- Structure ----------------

void Structure::addPart(StructurePart part) {
    mass_ += part.mass;
    parts_.push_back(std::move(part));
}

bool Structure::removePart(size_t index) {
    if (index >= parts_.size() || !parts_[index].alive) return false;
    mass_ -= parts_[index].mass;
    parts_[index].alive = false;
    return true;
}

void Structure::setTransform(Vec3 pos, Quat rot) {
    position_ = pos;
    rotation_ = rot;
}

AABB Structure::worldBounds() const {
    AABB box{position_, position_};
    for (const auto& p : parts_) {
        if (!p.alive) continue;
        const Vec3 w = position_ + rotation_.rotate(p.localOffset);
        box.min = {std::min(box.min.x, w.x - 0.5), std::min(box.min.y, w.y - 0.5), std::min(box.min.z, w.z - 0.5)};
        box.max = {std::max(box.max.x, w.x + 0.5), std::max(box.max.y, w.y + 0.5), std::max(box.max.z, w.z + 0.5)};
    }
    return box;
}

void Structure::applyImpulse(Vec3 force, double dt) {
    if (mass_ <= 0.0) return;
    velocity_ = velocity_ + force * (dt / mass_);
}

void Structure::integrate(double dt, IWorldBridge& bridge) {
    constexpr double friction = 0.90;  // amortecimento por tick
    velocity_ = velocity_ * friction;
    if (velocity_.length() < 1e-4) return;

    const Vec3 delta = velocity_ * dt;
    position_ = position_ + delta;

    // Move as partes e quem está em cima (transporte)
    for (auto& p : parts_) {
        if (!p.alive) continue;
        bridge.setEntityTransform(p.entityId, position_ + rotation_.rotate(p.localOffset), rotation_);
    }
    const AABB top{{worldBounds().min.x, worldBounds().max.y, worldBounds().min.z},
                   {worldBounds().max.x, worldBounds().max.y + 1.0, worldBounds().max.z}};
    for (uint64_t rider : bridge.entitiesOnTop(top)) {
        bridge.moveEntityBy(rider, delta);
    }
}

// ---------------- PhysicsEngine ----------------

void PhysicsEngine::onSuperGlueUse(uint64_t playerId, BlockPos clicked) {
    auto& sel = selections_[playerId];
    if (!sel.a) {
        sel.a = clicked;
        bridge_.sendMessage(playerId, "Ponto A definido.");
        return;
    }
    const auto a = *sel.a;
    sel.a.reset();
    if (auto id = assembleSelection(a, clicked)) {
        bridge_.sendMessage(playerId, "Estrutura criada (id " + std::to_string(*id) + ").");
    } else {
        bridge_.sendMessage(playerId, "Nenhum bloco sólido na seleção.");
    }
}

std::optional<Structure::Id> PhysicsEngine::assembleSelection(BlockPos a, BlockPos b) {
    const BlockPos lo{std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
    const BlockPos hi{std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};

    // Centro de massa provisório = centro geométrico da caixa
    const Vec3 origin{(lo.x + hi.x + 1) * 0.5, (lo.y + hi.y + 1) * 0.5, (lo.z + hi.z + 1) * 0.5};
    Structure s(nextId_, origin);

    for (int32_t x = lo.x; x <= hi.x; ++x)
    for (int32_t y = lo.y; y <= hi.y; ++y)
    for (int32_t z = lo.z; z <= hi.z; ++z) {
        const BlockPos p{x, y, z};
        auto block = bridge_.getBlock(p);
        if (!block || block->airLike) continue;

        const Vec3 local{x + 0.5 - origin.x, y + 0.5 - origin.y, z + 0.5 - origin.z};
        const std::string partType = "cme:part_" + block->typeId.substr(block->typeId.find(':') + 1);
        const uint64_t eid = bridge_.spawnPartEntity(partType, origin + local, Quat{});
        bridge_.setBlockAir(p);
        s.addPart({eid, local, partType, massForBlock(block->typeId), true});
    }

    if (s.parts().empty()) return std::nullopt;
    const Structure::Id id = nextId_++;
    structures_.emplace(id, std::move(s));
    return id;
}

void PhysicsEngine::tick(double dt) {
    for (auto& [id, s] : structures_) s.integrate(dt, bridge_);
}

bool PhysicsEngine::pushStructure(Structure::Id id, Vec3 force, double dt) {
    auto it = structures_.find(id);
    if (it == structures_.end()) return false;
    if (it->second.totalMass() > maxPushableMass) return false;  // pesada demais
    it->second.applyImpulse(force, dt);
    return true;
}

bool PhysicsEngine::breakPart(Structure::Id id, size_t partIndex, uint64_t playerId) {
    auto it = structures_.find(id);
    if (it == structures_.end()) return false;
    auto& s = it->second;
    if (partIndex >= s.parts().size()) return false;

    const auto& part = s.parts()[partIndex];
    bridge_.removeEntity(part.entityId);
    s.removePart(partIndex);
    // Opcional: devolver o item ao jogador aqui (ponte com inventário)
    (void)playerId;
    return true;
}

bool PhysicsEngine::attachBlock(Structure::Id id, Vec3 localOffset, const std::string& typeId) {
    auto it = structures_.find(id);
    if (it == structures_.end()) return false;
    const std::string partType = "cme:part_" + typeId.substr(typeId.find(':') + 1);
    const Quat rot = it->second.rotation();
    const Vec3 pos = it->second.position() + rot.rotate(localOffset);
    const uint64_t eid = bridge_.spawnPartEntity(partType, pos, rot);
    it->second.addPart({eid, localOffset, partType, massForBlock(typeId), true});
    return true;
}

const Structure* PhysicsEngine::find(Structure::Id id) const {
    auto it = structures_.find(id);
    return it == structures_.end() ? nullptr : &it->second;
}

}  // namespace cme::physics
