#pragma once
// CreateModEngine - PhysicsEngine (Etapa 1)
// C++20 puro. Sem includes do Minecraft: a integração fica em IWorldBridge.

#include <cstdint>
#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace cme::physics {

struct Vec3 {
    double x{}, y{}, z{};
    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    double length() const { return std::sqrt(dot(*this)); }
};

// Quaternion para rotação contínua sem gimbal lock.
struct Quat {
    double w{1}, x{}, y{}, z{};
    static Quat fromEuler(double pitchDeg, double yawDeg, double rollDeg);
    Quat operator*(const Quat& o) const;
    Vec3 rotate(const Vec3& v) const;
    Quat conjugate() const { return {w, -x, -y, -z}; }
};

struct BlockPos {
    int32_t x{}, y{}, z{};
    constexpr bool operator==(const BlockPos&) const = default;
};

struct BlockPosHash {
    size_t operator()(const BlockPos& p) const noexcept {
        size_t h = static_cast<size_t>(p.x) * 73856093u;
        h ^= static_cast<size_t>(p.y) * 19349663u;
        h ^= static_cast<size_t>(p.z) * 83492791u;
        return h;
    }
};

struct AABB {
    Vec3 min{}, max{};
    bool intersects(const AABB& o) const;
};

struct BlockSnapshot {
    std::string typeId;   // ex: "minecraft:stone"
    uint16_t    auxData{};
    bool        airLike{};  // ar, água, etc.: ignorado na seleção
};

// Massa por tipo de bloco. Fácil de trocar por um JSON futuro.
double massForBlock(const std::string& typeId);

// ---------------------------------------------------------------------------
// Ponte com o mundo (implementada no lado LeviLamina / hooks nativos)
// ---------------------------------------------------------------------------
class IWorldBridge {
public:
    virtual ~IWorldBridge() = default;

    virtual std::optional<BlockSnapshot> getBlock(BlockPos p) = 0;
    virtual bool setBlockAir(BlockPos p) = 0;
    virtual void sendMessage(uint64_t playerId, const std::string& text) = 0;

    // Entidades-parte
    virtual uint64_t spawnPartEntity(const std::string& partTypeId, Vec3 pos, Quat rot) = 0;
    virtual void     setEntityTransform(uint64_t entityId, Vec3 pos, Quat rot) = 0;
    virtual void     removeEntity(uint64_t entityId) = 0;

    // Transporte e colisão
    virtual std::vector<uint64_t> entitiesOnTop(const AABB& area) = 0;
    virtual void moveEntityBy(uint64_t entityId, Vec3 delta) = 0;
};

// ---------------------------------------------------------------------------
// Estrutura: corpo rígido formado por partes
// ---------------------------------------------------------------------------
struct StructurePart {
    uint64_t    entityId{};
    Vec3        localOffset{};   // relativo ao centro de massa, em blocos
    std::string partTypeId;      // ex: "cme:part_stone"
    double      mass{1.0};
    bool        alive{true};
};

class Structure {
public:
    using Id = uint32_t;

    Structure(Id id, Vec3 origin) : id_(id), position_(origin) {}

    Id   id() const { return id_; }
    Vec3 position() const { return position_; }
    Quat rotation() const { return rotation_; }
    double totalMass() const { return mass_; }
    const std::vector<StructurePart>& parts() const { return parts_; }

    void addPart(StructurePart part);
    bool removePart(size_t index);                 // quebrar sub-entidade
    void setTransform(Vec3 pos, Quat rot);
    AABB worldBounds() const;

    // Tick
    void applyImpulse(Vec3 force, double dt);
    void integrate(double dt, IWorldBridge& bridge);

private:
    Id   id_;
    Vec3 position_;
    Vec3 velocity_{};
    Quat rotation_{};
    double mass_{};
    std::vector<StructurePart> parts_;
};

// ---------------------------------------------------------------------------
// Motor principal
// ---------------------------------------------------------------------------
class PhysicsEngine {
public:
    explicit PhysicsEngine(IWorldBridge& bridge) : bridge_(bridge) {}

    // Hook do item cme:super_glue (chamado pelo evento de uso no bloco)
    void onSuperGlueUse(uint64_t playerId, BlockPos clicked);

    // Converte o volume A-B em uma estrutura. Retorna nullopt se vazio.
    std::optional<Structure::Id> assembleSelection(BlockPos a, BlockPos b);

    void tick(double dt);

    // Empurrão físico: só se a massa permitir (limite configurável)
    bool pushStructure(Structure::Id id, Vec3 force, double dt);

    // Interação com a estrutura montada
    bool breakPart(Structure::Id id, size_t partIndex, uint64_t playerId);
    bool attachBlock(Structure::Id id, Vec3 localOffset, const std::string& typeId);

    const Structure* find(Structure::Id id) const;

    double maxPushableMass = 2000.0;

private:
    struct Selection { std::optional<BlockPos> a; };

    IWorldBridge& bridge_;
    std::unordered_map<uint64_t, Selection> selections_;
    std::unordered_map<Structure::Id, Structure> structures_;
    Structure::Id nextId_{1};
};

}  // namespace cme::physics
