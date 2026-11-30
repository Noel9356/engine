// world module facade: owns embedded ecs and entity_world module instances
// and exposes both capabilities over one set of worlds. Every entity exists
// in both layers (one entity_world entity mirrored by one ecs entity) with
// generation-checked handle translation in both directions.

#include <engine/ecs/capabilities.hpp>
#include <engine/ecs/storage.hpp>
#include <engine/entity_world/capabilities.hpp>
#include <engine/kernel/module_api.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/world/types.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace engine::ecs::detail
{
ModuleInterface *createEmbeddedModule();
}

namespace engine::entity_world::detail
{
ModuleInterface *createEmbeddedModule();
}

namespace engine::world
{
namespace
{
using Entity = engine::ecs::Entity;

// One row of a bidirectional handle map: the source handle's generation and
// the mapped handle in the other layer. generation == 0 marks an unused row.
struct EntityMapEntry
{
    std::uint32_t generation   = 0;
    std::uint64_t mappedHandle = 0;
};

// One facade world: the underlying worlds in each layer, the two handle maps,
// and bookkeeping. commandBufferDestroys remembers which entity-world
// entities an ecs command buffer plans to destroy so the destroy can be
// mirrored when the buffer is applied. activeEcsQueries gates structural
// facade calls while a bridged query runs.
struct WorldBinding
{
    engine::ecs::WorldHandle                ecsWorld    = engine::ecs::invalidWorld;
    engine::entity_world::EntityWorldHandle entityWorld = engine::entity_world::invalidEntityWorld;

    std::vector<EntityMapEntry> entityToEcs;
    std::vector<EntityMapEntry> ecsToEntity;
    std::unordered_map<engine::ecs::CommandBufferHandle, std::vector<engine::entity_world::EntityHandle>>
                  commandBufferDestroys;
    std::uint32_t activeEcsQueries = 0;
};

// Raises and lowers a binding's query depth so the facade matches the ecs
// layer's InvalidDuringQuery contract around bridged chunk queries.
struct QueryDepthScope
{
    std::uint32_t &depth;
    explicit QueryDepthScope(std::uint32_t &value)
        : depth(value)
    {
        ++depth;
    }
    ~QueryDepthScope()
    {
        --depth;
    }
    QueryDepthScope(const QueryDepthScope &)            = delete;
    QueryDepthScope &operator=(const QueryDepthScope &) = delete;
};

// Module implementation: embeds the ecs and entity_world modules, forwards
// construct/start/stop to them, and serves both capabilities through facade
// tables that translate handles before delegating to the inner capabilities.
class WorldModule final : public engine::ModuleInterface
{
public:
    WorldModule()
        : ecsModule_(engine::ecs::detail::createEmbeddedModule()),
          entityWorldModule_(engine::entity_world::detail::createEmbeddedModule()),
          manifest_(makeManifest())
    {
        ecsCapability_ = static_cast<engine::ecs::EcsCapability *>(
            ecsModule_->capabilityPointerFor(engine::ecs::EcsCapability::capabilityName));
        entityWorldCapability_ = static_cast<engine::entity_world::EntityWorldCapability *>(
            entityWorldModule_->capabilityPointerFor(engine::entity_world::EntityWorldCapability::capabilityName));
        bindCapabilities();
    }

    const engine::ParticipantManifest &manifest() const override
    {
        return manifest_;
    }

    void construct(engine::ParticipantContext &context) override
    {
        ecsModule_->construct(context);
        entityWorldModule_->construct(context);
    }

    void start() override
    {
        // Starts both inner modules; if entity_world fails, ecs is stopped
        // again so the module stays consistent before rethrowing.
        ecsModule_->start();
        try
        {
            entityWorldModule_->start();
        }
        catch (...)
        {
            ecsModule_->stop();
            throw;
        }
    }

    void stop() override
    {
        worlds_.clear();
        entityWorldModule_->stop();
        ecsModule_->stop();
    }

    void *capabilityPointerFor(const std::string &name) override
    {
        if (name == engine::ecs::EcsCapability::capabilityName)
            return &ecsFacade_;
        if (name == engine::entity_world::EntityWorldCapability::capabilityName)
            return &entityWorldFacade_;
        return nullptr;
    }

private:
    static engine::ParticipantManifest makeManifest()
    {
        return engine::ParticipantManifest{
            .name                 = "world",
            .kind                 = engine::ParticipantKind::EngineModule,
            .version              = "0.1.0",
            .providedCapabilities = {"ecs", "entity_world"}};
    }

    // --- binding and handle resolution ----------------------------------------

    // Binding lookups. The ecs direction is a linear scan because the number
    // of open worlds is small and ecs handles are only inputs here.
    WorldBinding *world(engine::entity_world::EntityWorldHandle handle)
    {
        const auto found = worlds_.find(handle);
        return found == worlds_.end() ? nullptr : &found->second;
    }

    const WorldBinding *world(engine::entity_world::EntityWorldHandle handle) const
    {
        const auto found = worlds_.find(handle);
        return found == worlds_.end() ? nullptr : &found->second;
    }

    // Translate a handle across the layer boundary; a wrong generation or
    // unknown slot maps to the invalid entity.
    Entity mapEntity(const WorldBinding &binding, engine::entity_world::EntityHandle external) const noexcept
    {
        std::uint32_t slot       = 0;
        std::uint32_t generation = 0;
        if (!decodeEntityHandle(external, slot, generation) || slot >= binding.entityToEcs.size())
            return engine::ecs::invalidEntity;
        const EntityMapEntry &entry = binding.entityToEcs[slot];
        return entry.generation == generation ? entry.mappedHandle : engine::ecs::invalidEntity;
    }

    engine::entity_world::EntityHandle externalEntity(const WorldBinding &binding, Entity entity) const noexcept
    {
        std::uint32_t slot       = 0;
        std::uint32_t generation = 0;
        if (!decodeEntityHandle(entity, slot, generation) || slot >= binding.ecsToEntity.size())
            return engine::entity_world::invalidEntity;
        const EntityMapEntry &entry = binding.ecsToEntity[slot];
        return entry.generation == generation ? entry.mappedHandle : engine::entity_world::invalidEntity;
    }

    // Install/remove one row in both maps. Binding fails when either row is
    // already occupied (generation != 0).
    bool bindEntity(WorldBinding &binding, engine::entity_world::EntityHandle external, Entity internal)
    {
        std::uint32_t externalSlot       = 0;
        std::uint32_t externalGeneration = 0;
        std::uint32_t internalSlot       = 0;
        std::uint32_t internalGeneration = 0;
        if (!decodeEntityHandle(external, externalSlot, externalGeneration)
            || !decodeEntityHandle(internal, internalSlot, internalGeneration))
            return false;
        try
        {
            if (binding.entityToEcs.size() <= externalSlot)
                binding.entityToEcs.resize(static_cast<std::size_t>(externalSlot) + 1u);
            if (binding.ecsToEntity.size() <= internalSlot)
                binding.ecsToEntity.resize(static_cast<std::size_t>(internalSlot) + 1u);
        }
        catch (...)
        {
            return false;
        }
        EntityMapEntry &forward = binding.entityToEcs[externalSlot];
        EntityMapEntry &reverse = binding.ecsToEntity[internalSlot];
        if (forward.generation != 0 || reverse.generation != 0)
            return false;
        forward = EntityMapEntry{externalGeneration, internal};
        reverse = EntityMapEntry{internalGeneration, external};
        return true;
    }

    void unbindEntity(WorldBinding &binding, engine::entity_world::EntityHandle external) noexcept
    {
        std::uint32_t slot       = 0;
        std::uint32_t generation = 0;
        if (!decodeEntityHandle(external, slot, generation) || slot >= binding.entityToEcs.size())
            return;
        EntityMapEntry &forward = binding.entityToEcs[slot];
        if (forward.generation != generation)
            return;
        const Entity  internal           = forward.mappedHandle;
        std::uint32_t internalSlot       = 0;
        std::uint32_t internalGeneration = 0;
        if (decodeEntityHandle(internal, internalSlot, internalGeneration) && internalSlot < binding.ecsToEntity.size())
        {
            EntityMapEntry &reverse = binding.ecsToEntity[internalSlot];
            if (reverse.generation == internalGeneration)
                reverse = {};
        }
        forward = {};
    }

    // Guard helpers shared by the facade entries. Each resolves what the
    // delegating call needs and reports the matching error code; a null return
    // means the entry must fail without touching the inner capabilities.

    // The binding for a public world handle, or null with `error` written
    // when the handle is unknown.
    template <typename Error>
    WorldBinding *requireWorld(engine::entity_world::EntityWorldHandle handle, Error *error, Error failureCode)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr && error != nullptr)
            *error = failureCode;
        return binding;
    }

    // The ecs entity mirrored by an entity-world handle, or the invalid entity
    // with `error` written.
    Entity requireEcsEntity(WorldBinding *binding, engine::entity_world::EntityHandle external,
        engine::ecs::StorageError *error)
    {
        const Entity internal = binding != nullptr ? mapEntity(*binding, external) : engine::ecs::invalidEntity;
        if (internal == engine::ecs::invalidEntity && error != nullptr)
            *error = engine::ecs::StorageError::InvalidEntity;
        return internal;
    }

    // Whether `entity` is bound in the facade world (used by the entity_world
    // entries that fail silently on unknown handles).
    bool entityBound(const WorldBinding *binding, engine::entity_world::EntityHandle entity) const noexcept
    {
        return binding != nullptr && mapEntity(*binding, entity) != engine::ecs::invalidEntity;
    }

    // The pending destroy list of one command buffer, or null with `error`
    // written when the buffer handle is unknown.
    std::vector<engine::entity_world::EntityHandle> *requirePendingDestroys(WorldBinding *binding,
        engine::ecs::CommandBufferHandle commandBuffer, engine::ecs::StorageError *error)
    {
        if (binding == nullptr)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::InvalidInput;
            return nullptr;
        }
        const auto pending = binding->commandBufferDestroys.find(commandBuffer);
        if (pending == binding->commandBufferDestroys.end())
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::InvalidInput;
            return nullptr;
        }
        return &pending->second;
    }

    // Guard for the facade entries the ecs layer refuses mid-query:
    // `error` receives InvalidDuringQuery when a bridged query is running.
    template <typename Error>
    bool queryIdle(const WorldBinding *binding, Error *error)
    {
        if (binding != nullptr && binding->activeEcsQueries != 0)
        {
            if constexpr (std::is_same_v<Error, engine::ecs::StorageError>)
            {
                if (error != nullptr)
                    *error = engine::ecs::StorageError::InvalidDuringQuery;
            }
            else
            {
                if (error != nullptr)
                    *error = engine::entity_world::EntityWorldError::InvalidDuringQuery;
            }
            return false;
        }
        return true;
    }

    // After an ecs command buffer applied destroys: destroy and unbind every
    // entity-world mirror whose ecs entity no longer exists.
    void reconcileDestroyedEcsEntities(
        WorldBinding &binding, const std::vector<engine::entity_world::EntityHandle> &candidates)
    {
        for (const auto external : candidates)
        {
            const Entity internal = mapEntity(binding, external);
            if (internal == engine::ecs::invalidEntity
                || ecsCapability_->entityExists(ecsCapability_->self, binding.ecsWorld, internal))
                continue;
            entityWorldCapability_->destroyEntity(
                entityWorldCapability_->self, binding.entityWorld, external, false, nullptr);
            unbindEntity(binding, external);
        }
    }

    // After an entity_world-side destroy: every bound entity whose
    // entity-world counterpart no longer exists (the destroyed root and, for
    // recursive destroys, its whole subtree) loses its ecs mirror and its
    // binding rows. One linear sweep over the binding's map replaces walking
    // every candidate's ancestor chain, so a recursive destroy of a deep
    // hierarchy costs one pass over the population instead of one capability
    // call per ancestor of every destroyed entity.
    void unbindVanishedEntityWorldEntities(WorldBinding &binding)
    {
        for (std::uint32_t slot = 0; slot < binding.entityToEcs.size(); ++slot)
        {
            const EntityMapEntry entry = binding.entityToEcs[slot];
            if (entry.generation == 0)
                continue;
            const auto external = engine::world::makeEntityHandle(slot, entry.generation);
            if (entityWorldCapability_->entityExists(entityWorldCapability_->self, binding.entityWorld, external))
                continue;
            ecsCapability_->destroyEntity(ecsCapability_->self, binding.ecsWorld, entry.mappedHandle, nullptr);
            unbindEntity(binding, external);
        }
    }

    // Translates ecs chunk callbacks: entity handles are mapped to
    // entity-world handles before the consumer's callback runs; a chunk with
    // an unmapped entity aborts the query (false return).
    struct QueryBridge
    {
        WorldModule               *module   = nullptr;
        WorldBinding              *binding  = nullptr;
        engine::ecs::ChunkCallback callback = nullptr;
        void                      *userData = nullptr;
        // Internal failure flags. The ChunkCallback ABI has a single boolean
        // ("false = stop early"), which the ecs layer reads as success; these
        // flags let the facade distinguish its own translation failures from
        // the consumer's early stop and report them instead of silently
        // truncating the query.
        bool translationFailed = false;
        bool resourceFailed    = false;
    };

    static bool queryBridge(void *userData, const engine::ecs::ChunkView *chunk) noexcept
    {
        auto *bridge = static_cast<QueryBridge *>(userData);
        if (bridge == nullptr || bridge->module == nullptr || bridge->binding == nullptr || chunk == nullptr
            || bridge->callback == nullptr)
            return false;
        std::vector<engine::ecs::Entity>     entities;
        std::array<engine::ecs::Entity, 128> inlineEntities{};
        engine::ecs::Entity                 *output = inlineEntities.data();
        if (chunk->entityCount > inlineEntities.size())
        {
            try
            {
                entities.resize(chunk->entityCount);
                output = entities.data();
            }
            catch (...)
            {
                bridge->resourceFailed = true;
                return false;
            }
        }
        for (std::uint32_t index = 0; index < chunk->entityCount; ++index)
        {
            output[index] = bridge->module->externalEntity(*bridge->binding, chunk->entities[index]);
            if (output[index] == engine::ecs::invalidEntity)
            {
                // An ecs entity without a binding row (for example one leaked
                // by a failed inner destroy) must fail the query loudly, not
                // read as the consumer's early stop.
                bridge->translationFailed = true;
                return false;
            }
        }
        engine::ecs::ChunkView translated = *chunk;
        translated.entities               = output;
        return bridge->callback(bridge->userData, &translated);
    }

    // --- mirror creation with rollback -----------------------------------------

    // Maps an entity_world failure code onto the ecs enum for the facade
    // entries whose public error type is StorageError (createWorld can only
    // produce these two codes on either side).
    static engine::ecs::StorageError ecsErrorFromEntityWorld(engine::entity_world::EntityWorldError value) noexcept
    {
        return value == engine::entity_world::EntityWorldError::CapacityExceeded
                   ? engine::ecs::StorageError::CapacityExceeded
                   : engine::ecs::StorageError::ResourceFailure;
    }

    // Create the partner world so facade worlds always exist in both layers;
    // rolls the created side back when the partner fails. outError receives
    // the real inner failure code instead of a blanket ResourceFailure.
    engine::entity_world::EntityWorldHandle createEntityWorldForEcs(
        const engine::ecs::WorldDescription *description, engine::ecs::WorldHandle *outEcsWorld,
        engine::ecs::StorageError *outError)
    {
        if (outEcsWorld == nullptr)
            return engine::entity_world::invalidEntityWorld;
        engine::ecs::StorageError ecsError = engine::ecs::StorageError::None;
        *outEcsWorld = ecsCapability_->createWorld(ecsCapability_->self, description, &ecsError);
        if (*outEcsWorld == engine::ecs::invalidWorld)
        {
            if (outError != nullptr)
                *outError = ecsError;
            return engine::entity_world::invalidEntityWorld;
        }

        engine::entity_world::EntityWorldDescription entityDescription{};
        if (description != nullptr)
        {
            entityDescription.name                  = description->name;
            entityDescription.initialEntityCapacity = description->storage.initialEntityCapacity;
            entityDescription.maximumEntities       = description->storage.maximumEntities;
        }
        engine::entity_world::EntityWorldError entityWorldError = engine::entity_world::EntityWorldError::None;
        const auto                             entityWorld
            = entityWorldCapability_->createWorld(entityWorldCapability_->self, &entityDescription, &entityWorldError);
        if (entityWorld == engine::entity_world::invalidEntityWorld)
        {
            ecsCapability_->destroyWorld(ecsCapability_->self, *outEcsWorld);
            *outEcsWorld = engine::ecs::invalidWorld;
            if (outError != nullptr)
                *outError = ecsErrorFromEntityWorld(entityWorldError);
        }
        return entityWorld;
    }

    engine::ecs::WorldHandle createEcsWorldForEntityWorld(
        const engine::entity_world::EntityWorldDescription *description,
        engine::entity_world::EntityWorldHandle             entityWorld, engine::ecs::StorageError *outError)
    {
        engine::ecs::WorldDescription ecsDescription{};
        if (description != nullptr)
        {
            ecsDescription.name                          = description->name;
            ecsDescription.storage.initialEntityCapacity = description->initialEntityCapacity;
            ecsDescription.storage.maximumEntities       = description->maximumEntities;
        }
        engine::ecs::StorageError ecsError = engine::ecs::StorageError::None;
        const auto                 ecsWorld = ecsCapability_->createWorld(ecsCapability_->self, &ecsDescription, &ecsError);
        if (ecsWorld == engine::ecs::invalidWorld)
        {
            if (outError != nullptr)
                *outError = ecsError;
            entityWorldCapability_->destroyWorld(entityWorldCapability_->self, entityWorld);
        }
        return ecsWorld;
    }

    // Create the mirror entity in the other layer and bind it; on any
    // failure both sides are rolled back.
    engine::entity_world::EntityHandle createEntityForEcs(WorldBinding &binding, Entity ecsEntity)
    {
        engine::entity_world::EntityWorldError error    = engine::entity_world::EntityWorldError::None;
        const auto                             external = entityWorldCapability_->createEntity(
            entityWorldCapability_->self, binding.entityWorld, nullptr, &error);
        if (external == engine::entity_world::invalidEntity || !bindEntity(binding, external, ecsEntity))
        {
            if (external != engine::entity_world::invalidEntity)
                entityWorldCapability_->destroyEntity(
                    entityWorldCapability_->self, binding.entityWorld, external, false, nullptr);
            ecsCapability_->destroyEntity(ecsCapability_->self, binding.ecsWorld, ecsEntity, nullptr);
            return engine::entity_world::invalidEntity;
        }
        return external;
    }

    Entity createEcsEntityForEntityWorld(WorldBinding &binding, engine::entity_world::EntityHandle external)
    {
        const auto internal = ecsCapability_->createEntity(ecsCapability_->self, binding.ecsWorld, nullptr);
        if (internal == engine::ecs::invalidEntity || !bindEntity(binding, external, internal))
        {
            if (internal != engine::ecs::invalidEntity)
                ecsCapability_->destroyEntity(ecsCapability_->self, binding.ecsWorld, internal, nullptr);
            entityWorldCapability_->destroyEntity(
                entityWorldCapability_->self, binding.entityWorld, external, false, nullptr);
            return engine::ecs::invalidEntity;
        }
        return internal;
    }

    // --- ecs facade entries -----------------------------------------------------
    //
    // Each entry validates its handles through the guard helpers, translates
    // the public entity-world handles into the internal mirror handles, and
    // delegates to the inner capabilities.

    engine::ecs::WorldHandle ecsCreateWorld(const engine::ecs::WorldDescription *description,
        engine::ecs::StorageError *error)
    {
        // Returns the entity-world handle as the public world handle; the
        // inner ecs world handle stays internal.
        auto       ecsWorld    = engine::ecs::invalidWorld;
        const auto entityWorld = createEntityWorldForEcs(description, &ecsWorld, error);
        if (entityWorld == engine::entity_world::invalidEntityWorld)
        {
            if (error != nullptr && *error == engine::ecs::StorageError::None)
                *error = engine::ecs::StorageError::ResourceFailure;
            return engine::ecs::invalidWorld;
        }
        WorldBinding binding{};
        binding.ecsWorld    = ecsWorld;
        binding.entityWorld = entityWorld;
        try
        {
            worlds_.emplace(entityWorld, std::move(binding));
        }
        catch (...)
        {
            entityWorldCapability_->destroyWorld(entityWorldCapability_->self, entityWorld);
            ecsCapability_->destroyWorld(ecsCapability_->self, ecsWorld);
            if (error != nullptr)
                *error = engine::ecs::StorageError::ResourceFailure;
            return engine::ecs::invalidWorld;
        }
        if (error != nullptr)
            *error = engine::ecs::StorageError::None;
        return entityWorld;
    }

    void ecsDestroyWorld(engine::ecs::WorldHandle handle)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr || binding->activeEcsQueries != 0)
            return;
        ecsCapability_->destroyWorld(ecsCapability_->self, binding->ecsWorld);
        entityWorldCapability_->destroyWorld(entityWorldCapability_->self, binding->entityWorld);
        worlds_.erase(handle);
    }

    bool ecsWorldInfo(engine::ecs::WorldHandle handle, engine::ecs::WorldInfo *out)
    {
        WorldBinding *binding = world(handle);
        return binding != nullptr
               && ecsCapability_->worldInfo(ecsCapability_->self, binding->ecsWorld, out);
    }

    engine::ecs::ComponentId ecsRegisterComponent(
        engine::ecs::WorldHandle handle, const engine::ecs::ComponentDescription *description,
        engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        return binding == nullptr
                   ? engine::ecs::invalidComponent
                   : ecsCapability_->registerComponent(ecsCapability_->self, binding->ecsWorld, description, error);
    }

    engine::ecs::Entity ecsCreateEntity(engine::ecs::WorldHandle handle, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return engine::ecs::invalidEntity;
        // Public entities are entity-world handles; the ecs entity is the
        // internal mirror created for it.
        const auto internal = ecsCapability_->createEntity(ecsCapability_->self, binding->ecsWorld, error);
        if (internal == engine::ecs::invalidEntity)
            return engine::ecs::invalidEntity;
        const auto external = createEntityForEcs(*binding, internal);
        if (external == engine::entity_world::invalidEntity)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::ResourceFailure;
            return engine::ecs::invalidEntity;
        }
        if (error != nullptr)
            *error = engine::ecs::StorageError::None;
        return static_cast<engine::ecs::Entity>(external);
    }

    bool ecsDestroyEntity(engine::ecs::WorldHandle handle, engine::ecs::Entity entity, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        if (!queryIdle(binding, error))
            return false;
        const auto external = static_cast<engine::entity_world::EntityHandle>(entity);
        const auto internal = requireEcsEntity(binding, external, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        engine::entity_world::EntityWorldError worldError{};
        if (!entityWorldCapability_->destroyEntity(
                entityWorldCapability_->self, binding->entityWorld, external, false, &worldError))
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::InvalidEntity;
            return false;
        }
        const bool result = ecsCapability_->destroyEntity(ecsCapability_->self, binding->ecsWorld, internal, error);
        // The entity_world side is already gone, so the binding is stale
        // either way: dropping the rows keeps the slot reusable even when
        // the ecs destroy fails (a leaked ecs entity, if any, dies with
        // the world).
        unbindEntity(*binding, external);
        return result;
    }

    bool ecsEntityExists(engine::ecs::WorldHandle handle, engine::ecs::Entity entity)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr)
            return false;
        const auto internal = mapEntity(*binding, static_cast<engine::entity_world::EntityHandle>(entity));
        return internal != engine::ecs::invalidEntity
               && ecsCapability_->entityExists(ecsCapability_->self, binding->ecsWorld, internal);
    }

    bool ecsAddComponent(engine::ecs::WorldHandle handle, engine::ecs::Entity entity,
        engine::ecs::ComponentId component, const void *value, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        const auto internal = requireEcsEntity(binding, entity, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        return ecsCapability_->addComponent(ecsCapability_->self, binding->ecsWorld, internal, component, value, error);
    }

    bool ecsRemoveComponent(engine::ecs::WorldHandle handle, engine::ecs::Entity entity,
        engine::ecs::ComponentId component, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        const auto internal = requireEcsEntity(binding, entity, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        return ecsCapability_->removeComponent(
            ecsCapability_->self, binding->ecsWorld, internal, component, error);
    }

    bool ecsHasComponent(engine::ecs::WorldHandle handle, engine::ecs::Entity entity, engine::ecs::ComponentId component)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr)
            return false;
        const auto internal = mapEntity(*binding, static_cast<engine::entity_world::EntityHandle>(entity));
        return internal != engine::ecs::invalidEntity
               && ecsCapability_->hasComponent(ecsCapability_->self, binding->ecsWorld, internal, component);
    }

    void *ecsGetComponent(engine::ecs::WorldHandle handle, engine::ecs::Entity entity, engine::ecs::ComponentId component)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr)
            return nullptr;
        const auto internal = mapEntity(*binding, static_cast<engine::entity_world::EntityHandle>(entity));
        return internal == engine::ecs::invalidEntity
                   ? nullptr
                   : ecsCapability_->getComponent(ecsCapability_->self, binding->ecsWorld, internal, component);
    }

    engine::ecs::QueryId ecsCreateQuery(engine::ecs::WorldHandle handle,
        const engine::ecs::QueryDescription *description, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        return binding == nullptr
                   ? engine::ecs::invalidQuery
                   : ecsCapability_->createQuery(ecsCapability_->self, binding->ecsWorld, description, error);
    }

    bool ecsDestroyQuery(engine::ecs::WorldHandle handle, engine::ecs::QueryId query)
    {
        WorldBinding *binding = world(handle);
        return binding != nullptr && binding->activeEcsQueries == 0
               && ecsCapability_->destroyQuery(ecsCapability_->self, binding->ecsWorld, query);
    }

    bool ecsQueryChunks(engine::ecs::WorldHandle handle, engine::ecs::QueryId query,
        engine::ecs::ChunkCallback callback, void *userData, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        if (callback == nullptr)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::InvalidInput;
            return false;
        }
        QueryBridge bridge{this, binding, callback, userData};
        QueryDepthScope queryScope(binding->activeEcsQueries);
        const bool traversed = ecsCapability_->queryChunks(
            ecsCapability_->self, binding->ecsWorld, query, &queryBridge, &bridge, error);
        if (bridge.translationFailed)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::InvalidEntity;
            return false;
        }
        if (bridge.resourceFailed)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::ResourceFailure;
            return false;
        }
        return traversed;
    }

    engine::ecs::CommandBufferHandle ecsCreateCommandBuffer(
        engine::ecs::WorldHandle handle, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return engine::ecs::invalidCommandBuffer;
        const auto commandBuffer
            = ecsCapability_->createCommandBuffer(ecsCapability_->self, binding->ecsWorld, error);
        if (commandBuffer == engine::ecs::invalidCommandBuffer)
            return commandBuffer;
        try
        {
            binding->commandBufferDestroys.try_emplace(commandBuffer);
        }
        catch (...)
        {
            ecsCapability_->destroyCommandBuffer(ecsCapability_->self, binding->ecsWorld, commandBuffer);
            if (error != nullptr)
                *error = engine::ecs::StorageError::ResourceFailure;
            return engine::ecs::invalidCommandBuffer;
        }
        return commandBuffer;
    }

    bool ecsDestroyCommandBuffer(engine::ecs::WorldHandle handle, engine::ecs::CommandBufferHandle commandBuffer)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr)
            return false;
        const bool destroyed
            = ecsCapability_->destroyCommandBuffer(ecsCapability_->self, binding->ecsWorld, commandBuffer);
        if (destroyed)
            binding->commandBufferDestroys.erase(commandBuffer);
        return destroyed;
    }

    bool ecsCommandAddDefaultComponent(engine::ecs::WorldHandle handle, engine::ecs::CommandBufferHandle buffer,
        engine::ecs::Entity entity, engine::ecs::ComponentId component, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        const auto internal = requireEcsEntity(binding, entity, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        return ecsCapability_->commandAddDefaultComponent(
            ecsCapability_->self, binding->ecsWorld, buffer, internal, component, error);
    }

    bool ecsCommandRemoveComponent(engine::ecs::WorldHandle handle, engine::ecs::CommandBufferHandle buffer,
        engine::ecs::Entity entity, engine::ecs::ComponentId component, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        const auto internal = requireEcsEntity(binding, entity, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        return ecsCapability_->commandRemoveComponent(
            ecsCapability_->self, binding->ecsWorld, buffer, internal, component, error);
    }

    // Records the external handle so applyCommandBuffer can mirror the
    // destroy into entity_world once ecs has applied it.
    bool ecsCommandDestroyEntity(engine::ecs::WorldHandle handle, engine::ecs::CommandBufferHandle buffer,
        engine::ecs::Entity entity, engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        const auto external = static_cast<engine::entity_world::EntityHandle>(entity);
        const auto internal = requireEcsEntity(binding, external, error);
        if (internal == engine::ecs::invalidEntity)
            return false;
        auto *pending = requirePendingDestroys(binding, buffer, error);
        if (pending == nullptr)
            return false;
        try
        {
            pending->push_back(external);
        }
        catch (...)
        {
            if (error != nullptr)
                *error = engine::ecs::StorageError::ResourceFailure;
            return false;
        }
        const bool queued = ecsCapability_->commandDestroyEntity(
            ecsCapability_->self, binding->ecsWorld, buffer, internal, error);
        if (!queued)
            pending->pop_back();
        return queued;
    }

    // Applies the ecs buffer, then mirrors the queued destroys into
    // entity_world; skipped when the apply failed with InvalidDuringQuery
    // (nothing was changed).
    bool ecsApplyCommandBuffer(engine::ecs::WorldHandle handle, engine::ecs::CommandBufferHandle buffer,
        engine::ecs::StorageError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::ecs::StorageError::InvalidInput);
        if (binding == nullptr)
            return false;
        if (!queryIdle(binding, error))
            return false;
        auto *pending = requirePendingDestroys(binding, buffer, error);
        if (pending == nullptr)
            return false;
        engine::ecs::StorageError applyError = engine::ecs::StorageError::None;
        const bool                result
            = ecsCapability_->applyCommandBuffer(ecsCapability_->self, binding->ecsWorld, buffer, &applyError);
        if (applyError != engine::ecs::StorageError::InvalidDuringQuery)
        {
            reconcileDestroyedEcsEntities(*binding, *pending);
            pending->clear();
        }
        if (error != nullptr)
            *error = applyError;
        return result;
    }

    // --- entity_world facade entries --------------------------------------------

    engine::entity_world::EntityWorldHandle entityWorldCreateWorld(
        const engine::entity_world::EntityWorldDescription *description,
        engine::entity_world::EntityWorldError             *error)
    {
        const auto entityWorld = entityWorldCapability_->createWorld(entityWorldCapability_->self, description, error);
        if (entityWorld == engine::entity_world::invalidEntityWorld)
            return engine::entity_world::invalidEntityWorld;
        engine::ecs::StorageError ecsError = engine::ecs::StorageError::None;
        const auto                 ecsWorld = createEcsWorldForEntityWorld(description, entityWorld, &ecsError);
        if (ecsWorld == engine::ecs::invalidWorld)
        {
            if (error != nullptr)
                *error = ecsError == engine::ecs::StorageError::CapacityExceeded
                             ? engine::entity_world::EntityWorldError::CapacityExceeded
                             : engine::entity_world::EntityWorldError::ResourceFailure;
            return engine::entity_world::invalidEntityWorld;
        }
        WorldBinding binding{};
        binding.ecsWorld    = ecsWorld;
        binding.entityWorld = entityWorld;
        try
        {
            worlds_.emplace(entityWorld, std::move(binding));
        }
        catch (...)
        {
            ecsCapability_->destroyWorld(ecsCapability_->self, ecsWorld);
            entityWorldCapability_->destroyWorld(entityWorldCapability_->self, entityWorld);
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::ResourceFailure;
            return engine::entity_world::invalidEntityWorld;
        }
        if (error != nullptr)
            *error = engine::entity_world::EntityWorldError::None;
        return entityWorld;
    }

    void entityWorldDestroyWorld(engine::entity_world::EntityWorldHandle handle)
    {
        WorldBinding *binding = world(handle);
        if (binding == nullptr || binding->activeEcsQueries != 0)
            return;
        entityWorldCapability_->destroyWorld(entityWorldCapability_->self, binding->entityWorld);
        ecsCapability_->destroyWorld(ecsCapability_->self, binding->ecsWorld);
        worlds_.erase(handle);
    }

    bool entityWorldWorldInfo(engine::entity_world::EntityWorldHandle handle, engine::entity_world::EntityWorldInfo *out)
    {
        WorldBinding *binding = world(handle);
        return binding != nullptr
               && entityWorldCapability_->worldInfo(entityWorldCapability_->self, binding->entityWorld, out);
    }

    engine::entity_world::EntityHandle entityWorldCreateEntity(
        engine::entity_world::EntityWorldHandle handle, const engine::entity_world::EntityDescription *description,
        engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::entity_world::EntityWorldError::InvalidHandle);
        if (binding == nullptr)
            return engine::entity_world::invalidEntity;
        const auto external = entityWorldCapability_->createEntity(
            entityWorldCapability_->self, binding->entityWorld, description, error);
        if (external == engine::entity_world::invalidEntity)
            return external;
        if (createEcsEntityForEntityWorld(*binding, external) == engine::ecs::invalidEntity)
        {
            // The mirror creation rolled both sides back; report the failure
            // instead of returning an invalid entity with a None error code.
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::ResourceFailure;
            return engine::entity_world::invalidEntity;
        }
        return external;
    }

    bool entityWorldDestroyEntity(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, bool recursive, engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::entity_world::EntityWorldError::InvalidHandle);
        if (binding == nullptr)
            return false;
        if (!queryIdle(binding, error))
            return false;
        if (mapEntity(*binding, entity) == engine::ecs::invalidEntity)
        {
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::InvalidHandle;
            return false;
        }
        const bool result = entityWorldCapability_->destroyEntity(
            entityWorldCapability_->self, binding->entityWorld, entity, recursive, error);
        if (result)
            unbindVanishedEntityWorldEntities(*binding);
        return result;
    }

    // True only when the entity exists in both layers (consistency
    // check between the mirrors).
    bool entityWorldEntityExists(engine::entity_world::EntityWorldHandle handle, engine::entity_world::EntityHandle entity)
    {
        WorldBinding *binding = world(handle);
        if (!entityBound(binding, entity))
            return false;
        return entityWorldCapability_->entityExists(entityWorldCapability_->self, binding->entityWorld, entity)
               && ecsCapability_->entityExists(
                   ecsCapability_->self, binding->ecsWorld, mapEntity(*binding, entity));
    }

    bool entityWorldSetEntityEnabled(
        engine::entity_world::EntityWorldHandle handle, engine::entity_world::EntityHandle entity, bool enabled)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
               && entityWorldCapability_->setEntityEnabled(
                   entityWorldCapability_->self, binding->entityWorld, entity, enabled);
    }

    bool entityWorldIsEntityEnabled(
        engine::entity_world::EntityWorldHandle handle, engine::entity_world::EntityHandle entity, bool *out)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
               && entityWorldCapability_->isEntityEnabled(
                   entityWorldCapability_->self, binding->entityWorld, entity, out);
    }

    bool entityWorldSetLocalTransform(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, const engine::entity_world::Transform *transform,
        engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = world(handle);
        if (!entityBound(binding, entity))
        {
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::InvalidHandle;
            return false;
        }
        return entityWorldCapability_->setLocalTransform(
            entityWorldCapability_->self, binding->entityWorld, entity, transform, error);
    }

    bool entityWorldGetLocalTransform(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, engine::entity_world::Transform *out)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
               && entityWorldCapability_->getLocalTransform(
                   entityWorldCapability_->self, binding->entityWorld, entity, out);
    }

    bool entityWorldGetWorldTransform(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, engine::entity_world::Transform *out)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
               && entityWorldCapability_->getWorldTransform(
                   entityWorldCapability_->self, binding->entityWorld, entity, out);
    }

    bool entityWorldSetParent(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, engine::entity_world::EntityHandle parent, bool preserve,
        engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = world(handle);
        if (!entityBound(binding, entity)
            || (parent != engine::entity_world::invalidEntity && !entityBound(binding, parent)))
        {
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::InvalidHandle;
            return false;
        }
        return entityWorldCapability_->setParent(
            entityWorldCapability_->self, binding->entityWorld, entity, parent, preserve, error);
    }

    engine::entity_world::EntityHandle entityWorldGetParent(
        engine::entity_world::EntityWorldHandle handle, engine::entity_world::EntityHandle entity)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
                   ? entityWorldCapability_->getParent(entityWorldCapability_->self, binding->entityWorld, entity)
                   : engine::entity_world::invalidEntity;
    }

    std::uint32_t entityWorldCopyEntities(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle *out, std::uint32_t capacity, std::uint32_t *total)
    {
        WorldBinding *binding = world(handle);
        return binding != nullptr
                   ? entityWorldCapability_->copyEntities(
                       entityWorldCapability_->self, binding->entityWorld, out, capacity, total)
                   : (total != nullptr ? (*total = 0, 0u) : 0u);
    }

    bool entityWorldCopyEntityName(engine::entity_world::EntityWorldHandle handle,
        engine::entity_world::EntityHandle entity, char *out, std::uint32_t capacity, std::uint32_t *required)
    {
        WorldBinding *binding = world(handle);
        return entityBound(binding, entity)
               && entityWorldCapability_->copyEntityName(
                   entityWorldCapability_->self, binding->entityWorld, entity, out, capacity, required);
    }

    bool entityWorldSaveWorld(engine::entity_world::EntityWorldHandle handle, const char *path,
        engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::entity_world::EntityWorldError::InvalidHandle);
        return binding != nullptr
               && entityWorldCapability_->saveWorld(entityWorldCapability_->self, binding->entityWorld, path, error);
    }

    // Loads the entity world, then rebuilds the ecs mirror from scratch:
    // old command buffers and entities are discarded and one ecs entity
    // is created for every loaded entity.
    bool entityWorldLoadWorld(engine::entity_world::EntityWorldHandle handle, const char *path,
        engine::entity_world::EntityWorldError *error)
    {
        WorldBinding *binding = requireWorld(handle, error, engine::entity_world::EntityWorldError::InvalidHandle);
        if (binding == nullptr)
            return false;
        if (!queryIdle(binding, error))
            return false;
        if (!entityWorldCapability_->loadWorld(entityWorldCapability_->self, binding->entityWorld, path, error))
            return false;
        for (const auto &[commandBuffer, pending] : binding->commandBufferDestroys)
        {
            (void)pending;
            ecsCapability_->destroyCommandBuffer(ecsCapability_->self, binding->ecsWorld, commandBuffer);
        }
        binding->commandBufferDestroys.clear();
        for (std::uint32_t slot = 0; slot < binding->entityToEcs.size(); ++slot)
        {
            const EntityMapEntry entry = binding->entityToEcs[slot];
            if (entry.generation != 0)
                ecsCapability_->destroyEntity(ecsCapability_->self, binding->ecsWorld, entry.mappedHandle, nullptr);
        }
        binding->entityToEcs.clear();
        binding->ecsToEntity.clear();
        std::uint32_t total = 0;
        entityWorldCapability_->copyEntities(entityWorldCapability_->self, binding->entityWorld, nullptr, 0, &total);
        std::vector<engine::entity_world::EntityHandle> entities;
        try
        {
            entities.resize(total);
        }
        catch (...)
        {
            // The mirror rebuild's allocation failed after the inner
            // load already replaced the entity-world population: drain
            // that population with a stack-buffer chunk loop (no
            // allocations) so the binding ends in the same empty state
            // the mid-load rollback below produces, instead of a
            // populated world without mirrors.
            drainEntityWorldPopulation(*binding);
            if (error != nullptr)
                *error = engine::entity_world::EntityWorldError::ResourceFailure;
            return false;
        }
        if (total != 0)
            entityWorldCapability_->copyEntities(
                entityWorldCapability_->self, binding->entityWorld, entities.data(), total, nullptr);
        for (const auto external : entities)
            if (createEcsEntityForEntityWorld(*binding, external) == engine::ecs::invalidEntity)
            {
                // Mirror creation failed mid-load: release everything
                // this call brought in (all mirrors, then the loaded
                // entity-world population the inner load replaced) so the
                // binding is left empty instead of half-mirrored.
                for (std::uint32_t mirrorSlot = 0; mirrorSlot < binding->entityToEcs.size(); ++mirrorSlot)
                {
                    const EntityMapEntry mirror = binding->entityToEcs[mirrorSlot];
                    if (mirror.generation != 0)
                        ecsCapability_->destroyEntity(
                            ecsCapability_->self, binding->ecsWorld, mirror.mappedHandle, nullptr);
                }
                binding->entityToEcs.clear();
                binding->ecsToEntity.clear();
                for (const auto remaining : entities)
                    entityWorldCapability_->destroyEntity(
                        entityWorldCapability_->self, binding->entityWorld, remaining, false, nullptr);
                if (error != nullptr)
                    *error = engine::entity_world::EntityWorldError::ResourceFailure;
                return false;
            }
        if (error != nullptr)
            *error = engine::entity_world::EntityWorldError::None;
        return true;
    }

    // Destroys the loaded entity-world population in bounded chunks without
    // allocating (the allocation-failure rollback of entityWorldLoadWorld).
    void drainEntityWorldPopulation(WorldBinding &binding) noexcept
    {
        std::array<engine::entity_world::EntityHandle, 256> drainChunk{};
        bool                                                anyDestroyed = true;
        while (anyDestroyed)
        {
            const std::uint32_t drained = entityWorldCapability_->copyEntities(
                entityWorldCapability_->self, binding.entityWorld, drainChunk.data(),
                static_cast<std::uint32_t>(drainChunk.size()), nullptr);
            if (drained == 0)
                break;
            anyDestroyed = false;
            for (std::uint32_t index = 0; index < drained; ++index)
            {
                // Call unconditionally (the short-circuit must sit on
                // the accumulator side): skipping destroys would remove
                // one entity per pass and turn the drain quadratic.
                anyDestroyed = entityWorldCapability_->destroyEntity(
                                   entityWorldCapability_->self,
                                   binding.entityWorld,
                                   drainChunk[index],
                                   true,
                                   nullptr)
                               || anyDestroyed;
            }
        }
    }

    // --- capability binding ------------------------------------------------------

    // The two facade capability tables. Worlds are keyed by the entity-world
    // handle, so the ecs facade's world handle and the entity_world handle of
    // one binding are the same value.
    void bindCapabilities()
    {
        ecsFacade_.abi  = engine::ecs::ecsCapabilityAbi;
        ecsFacade_.self = this;
        entityWorldFacade_.abi  = engine::entity_world::entityWorldCapabilityAbi;
        entityWorldFacade_.self = this;
#define ENGINE_WORLD_FACADE_BIND(table, field, method)                                                                 \
    table.field = [](void *self, auto... args) -> decltype(auto)                                                       \
    { return static_cast<WorldModule *>(self)->method(args...); }
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, createWorld, ecsCreateWorld);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, destroyWorld, ecsDestroyWorld);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, worldInfo, ecsWorldInfo);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, registerComponent, ecsRegisterComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, createEntity, ecsCreateEntity);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, destroyEntity, ecsDestroyEntity);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, entityExists, ecsEntityExists);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, addComponent, ecsAddComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, removeComponent, ecsRemoveComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, hasComponent, ecsHasComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, getComponent, ecsGetComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, createQuery, ecsCreateQuery);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, destroyQuery, ecsDestroyQuery);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, queryChunks, ecsQueryChunks);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, createCommandBuffer, ecsCreateCommandBuffer);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, destroyCommandBuffer, ecsDestroyCommandBuffer);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, commandAddDefaultComponent, ecsCommandAddDefaultComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, commandRemoveComponent, ecsCommandRemoveComponent);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, commandDestroyEntity, ecsCommandDestroyEntity);
        ENGINE_WORLD_FACADE_BIND(ecsFacade_, applyCommandBuffer, ecsApplyCommandBuffer);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, createWorld, entityWorldCreateWorld);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, destroyWorld, entityWorldDestroyWorld);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, worldInfo, entityWorldWorldInfo);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, createEntity, entityWorldCreateEntity);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, destroyEntity, entityWorldDestroyEntity);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, entityExists, entityWorldEntityExists);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, setEntityEnabled, entityWorldSetEntityEnabled);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, isEntityEnabled, entityWorldIsEntityEnabled);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, setLocalTransform, entityWorldSetLocalTransform);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, getLocalTransform, entityWorldGetLocalTransform);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, getWorldTransform, entityWorldGetWorldTransform);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, setParent, entityWorldSetParent);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, getParent, entityWorldGetParent);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, copyEntities, entityWorldCopyEntities);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, copyEntityName, entityWorldCopyEntityName);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, saveWorld, entityWorldSaveWorld);
        ENGINE_WORLD_FACADE_BIND(entityWorldFacade_, loadWorld, entityWorldLoadWorld);
#undef ENGINE_WORLD_FACADE_BIND
    }

    // The embedded inner modules with their own capability tables (the
    // facades above delegate into these).
    std::unique_ptr<engine::ModuleInterface>                                  ecsModule_;
    std::unique_ptr<engine::ModuleInterface>                                  entityWorldModule_;
    engine::ecs::EcsCapability                                               *ecsCapability_         = nullptr;
    engine::entity_world::EntityWorldCapability                              *entityWorldCapability_ = nullptr;
    engine::ecs::EcsCapability                                                ecsFacade_{};
    engine::entity_world::EntityWorldCapability                               entityWorldFacade_{};
    engine::ParticipantManifest                                               manifest_;
    std::unordered_map<engine::entity_world::EntityWorldHandle, WorldBinding> worlds_;
};
} // namespace
} // namespace engine::world

// Module entry point queried by the kernel after dlopen: one .so providing
// both ecs and entity_world; no required/optional capabilities, no
// permissions.
extern "C" ENGINE_MODULE_EXPORT const engine::EngineModuleEntryTable *engineQueryModuleEntryTable()
{
    static const char *const                    provided[] = {"ecs", "entity_world"};
    static const engine::EngineModuleEntryTable entry{
        .abiVersion              = engine::engineModuleAbiVersion,
        .moduleName              = "world",
        .moduleVersion           = "0.1.0",
        .createModule            = []() -> engine::ModuleInterface            *{ return new engine::world::WorldModule(); },
        .providedCapabilities    = provided,
        .providedCapabilityCount = 2,
        .requiredCapabilities    = nullptr,
        .requiredCapabilityCount = 0,
        .optionalCapabilities    = nullptr,
        .optionalCapabilityCount = 0,
        .declaredPermissions     = nullptr,
        .declaredPermissionCount = 0};
    return &entry;
}
