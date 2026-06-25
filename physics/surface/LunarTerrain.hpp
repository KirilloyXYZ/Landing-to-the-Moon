#pragma once

#include "core/sequence/SequenceHelpers.hpp"
#include "math/Vector3.hpp"
#include "physics/Environment.hpp"

#include <utility>

namespace lunar::physics {

// Настройки процедурного лунного рельефа вокруг посадочной точки.
// Используется: simulation RealtimeSimulation.cpp makeTerrain, tests core_smoke_tests.cpp testWorldAndTerrainDataAreRenderable.
struct LunarTerrainConfig {
    // Радиус тела, на котором лежит локальный terrain-патч.
    double bodyRadiusM = 1'737'400.0;

    // Радиус генерируемого локального участка посадки в метрах.
    double patchRadiusM = 80'000.0;

    // Общий вертикальный сдвиг рельефа: удобно поднимать/опускать всю площадку сразу.
    double verticalOffsetM = 0.0;

    // Базовая плотность случайных кратеров. Они генерируются один раз по seed,
    // поэтому порядок вызовов heightAt/normalAt не меняет рельеф.
    int craterCount = 86;
    unsigned int craterSeed = 42;

    // Амплитуда физического рельефа в метрах, не в визуальных OpenGL-единицах.
    double reliefStrengthM = 15.0;

    // Небольшая подготовленная площадка вокруг цели x=z=0.
    // Она оставляет понятную точку посадки, но вокруг остается настоящий лунный рельеф.
    double landingPadRadiusM = 2.5;
    double landingPadBlendRadiusM = 8.0;

    // Радиус, внутри которого кратеры и мелкий рельеф участвуют в физике.
    // Дальше рельеф плавно уходит в гладкую сферу, а дальняя детализация живет уже в визуале.
    double physicalDetailRadiusM = 680.0;
    double physicalDetailBlendRadiusM = 2200.0;

    // Шаг конечной разности для нормалей рельефа.
    double normalSampleStepM = 2.0;
};

// Локальный сэмпл поверхности: высота, нормаль, наклон и грубость в одной точке.
// Используется: simulation DustEmissionModel.cpp terrainRoughnessAt, physics surface/LunarTerrain.cpp sampleTerrainLocal.
struct SurfaceSample {
    double heightM = 0.0;
    math::Vector3 normalLocal = math::Vector3::unitY();
    double slopeRad = 0.0;
    double roughness = 0.0;
};

// Готовая сетка terrain-патча для визуала: локальные позиции, нормали и индексы.
// Используется: simulation RealtimeSimulation.cpp terrainMeshPatchLocal, visual spatial.py terrain_patch_local, tests core_smoke_tests.cpp testWorldAndTerrainDataAreRenderable.
struct TerrainMeshPatch {
    core::Sequence<math::Vector3>* positionsLocal =
        core::MakeSequence<math::Vector3>();
    core::Sequence<math::Vector3>* normalsLocal =
        core::MakeSequence<math::Vector3>();
    core::Sequence<unsigned int>* indices =
        core::MakeSequence<unsigned int>();

    TerrainMeshPatch() = default;

    ~TerrainMeshPatch() {
        core::DeleteSequence(positionsLocal);
        core::DeleteSequence(normalsLocal);
        core::DeleteSequence(indices);
    }

    TerrainMeshPatch(const TerrainMeshPatch& other)
        : positionsLocal(core::CloneSequenceOrEmpty(other.positionsLocal)),
          normalsLocal(core::CloneSequenceOrEmpty(other.normalsLocal)),
          indices(core::CloneSequenceOrEmpty(other.indices)) {}

    TerrainMeshPatch& operator=(const TerrainMeshPatch& other) {
        if (this != &other) {
            TerrainMeshPatch copy(other);
            swap(copy);
        }
        return *this;
    }

    TerrainMeshPatch(TerrainMeshPatch&& other) noexcept
        : positionsLocal(other.positionsLocal),
          normalsLocal(other.normalsLocal),
          indices(other.indices) {
        other.positionsLocal = nullptr;
        other.normalsLocal = nullptr;
        other.indices = nullptr;
    }

    TerrainMeshPatch& operator=(TerrainMeshPatch&& other) noexcept {
        if (this != &other) {
            TerrainMeshPatch moved(std::move(other));
            swap(moved);
        }
        return *this;
    }

    void swap(TerrainMeshPatch& other) noexcept {
        core::SwapSequencePointers(positionsLocal, other.positionsLocal);
        core::SwapSequencePointers(normalsLocal, other.normalsLocal);
        core::SwapSequencePointers(indices, other.indices);
    }
};

// Физический рельеф Луны: сферическая кривизна, кратеры, мелкая шероховатость
// и подготовленная площадка около цели.
// Используется: simulation RealtimeSimulation.cpp makeTerrain, physics Environment.cpp terrainHeight.
class ProceduralLunarTerrain final : public TerrainModel {
public:
    explicit ProceduralLunarTerrain(LunarTerrainConfig config = {});
    ~ProceduralLunarTerrain() override;

    ProceduralLunarTerrain(const ProceduralLunarTerrain& other);
    ProceduralLunarTerrain& operator=(const ProceduralLunarTerrain& other);
    ProceduralLunarTerrain(ProceduralLunarTerrain&& other) noexcept;
    ProceduralLunarTerrain& operator=(ProceduralLunarTerrain&& other) noexcept;

    // Высота поверхности в локальных координатах посадочного участка.
    // Используется: physics Environment.cpp terrainHeight, physics surface/LunarTerrain.cpp sampleTerrainLocal.
    double heightAt(double x, double z) const override;
    // Нормаль поверхности в локальных координатах посадочного участка.
    // Используется: physics Environment.cpp terrainNormal, physics surface/LunarTerrain.cpp generateTerrainMeshPatch.
    math::Vector3 normalAt(double x, double z) const override;

private:
    struct Crater {
        double x = 0.0;
        double z = 0.0;
        double radius = 1.0;
        double depth = 0.0;
    };

    static double smoothstep(double value);
    static double sphereCapHeight(double x, double z, double bodyRadiusM);
    static double craterWobble(double craterX, double craterZ, double angle);

    void generateCraters();
    double rawHeightUnnormalized(double x, double z) const;
    double physicalDetailFade(double x, double z) const;
    double craterOffset(double x, double z) const;
    double fineRelief(double x, double z) const;
    double applyLandingPad(double x, double z, double height) const;
    void swap(ProceduralLunarTerrain& other) noexcept;

    LunarTerrainConfig mConfig;
    core::Sequence<Crater>* mCraters = nullptr;
    double mReferenceHeightAtTarget = 0.0;
};

// Берет полный локальный сэмпл terrain: height/normal/slope/roughness.
// Используется: simulation DustEmissionModel.cpp terrainRoughnessAt.
SurfaceSample sampleTerrainLocal(const TerrainModel& terrain, double x, double z);
// Строит регулярную сетку terrain-патча для Python-визуала.
// Используется: simulation RealtimeSimulation.cpp terrainMeshPatchLocal, tests core_smoke_tests.cpp testWorldAndTerrainDataAreRenderable.
TerrainMeshPatch generateTerrainMeshPatch(
    const TerrainModel& terrain,
    double centerX,
    double centerZ,
    double sizeM,
    int resolution);

} // namespace lunar::physics
