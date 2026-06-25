#include "physics/surface/LunarTerrain.hpp"

#include "math/MathUtils.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace lunar::physics {

namespace {
const double kPi = 3.141592653589793238462643383279502884;
const unsigned int kMaxTerrainIndex = static_cast<unsigned int>(-1);

double clamp01(double value) {
    return std::max(0.0, std::min(1.0, value));
}
} // namespace

ProceduralLunarTerrain::ProceduralLunarTerrain(LunarTerrainConfig config)
    : mConfig(config),
      mCraters(core::MakeSequence<Crater>()) {
    if (mConfig.bodyRadiusM <= 1.0) {
        throw std::runtime_error("Terrain body radius must be positive.");
    }
    if (mConfig.patchRadiusM <= 1.0) {
        throw std::runtime_error("Terrain patch radius must be positive.");
    }
    if (mConfig.landingPadRadiusM < 0.0 || mConfig.landingPadBlendRadiusM < mConfig.landingPadRadiusM) {
        throw std::runtime_error("Invalid lunar terrain landing pad radii.");
    }
    if (mConfig.physicalDetailRadiusM < 0.0 ||
        mConfig.physicalDetailBlendRadiusM < mConfig.physicalDetailRadiusM) {
        throw std::runtime_error("Invalid lunar terrain physical detail radii.");
    }
    if (mConfig.normalSampleStepM <= 0.0) {
        mConfig.normalSampleStepM = 2.0;
    }

    generateCraters();
    mReferenceHeightAtTarget = rawHeightUnnormalized(0.0, 0.0);
}

ProceduralLunarTerrain::~ProceduralLunarTerrain() {
    core::DeleteSequence(mCraters);
}

ProceduralLunarTerrain::ProceduralLunarTerrain(
    const ProceduralLunarTerrain& other)
    : mConfig(other.mConfig),
      mCraters(core::CloneSequenceOrEmpty(other.mCraters)),
      mReferenceHeightAtTarget(other.mReferenceHeightAtTarget) {}

ProceduralLunarTerrain& ProceduralLunarTerrain::operator=(
    const ProceduralLunarTerrain& other) {
    if (this != &other) {
        ProceduralLunarTerrain copy(other);
        swap(copy);
    }
    return *this;
}

ProceduralLunarTerrain::ProceduralLunarTerrain(
    ProceduralLunarTerrain&& other) noexcept
    : mConfig(other.mConfig),
      mCraters(other.mCraters),
      mReferenceHeightAtTarget(other.mReferenceHeightAtTarget) {
    other.mCraters = nullptr;
}

ProceduralLunarTerrain& ProceduralLunarTerrain::operator=(
    ProceduralLunarTerrain&& other) noexcept {
    if (this != &other) {
        core::DeleteSequence(mCraters);
        mConfig = other.mConfig;
        mCraters = other.mCraters;
        mReferenceHeightAtTarget = other.mReferenceHeightAtTarget;
        other.mCraters = nullptr;
    }
    return *this;
}

void ProceduralLunarTerrain::swap(ProceduralLunarTerrain& other) noexcept {
    using std::swap;
    swap(mConfig, other.mConfig);
    core::SwapSequencePointers(mCraters, other.mCraters);
    swap(mReferenceHeightAtTarget, other.mReferenceHeightAtTarget);
}

double ProceduralLunarTerrain::heightAt(double x, double z) const {
    // Нормализуем высоту так, чтобы target x=z=0 оставался нулевой опорой,
    // а не плавал вместе с глобальной сферической кривизной/кратерами.
    // Используется: physics Environment.cpp terrainHeight, physics surface/LunarTerrain.cpp normalAt.
    const double normalizedHeight = rawHeightUnnormalized(x, z) - mReferenceHeightAtTarget;
    return applyLandingPad(x, z, normalizedHeight) + mConfig.verticalOffsetM;
}

math::Vector3 ProceduralLunarTerrain::normalAt(double x, double z) const {
    // Нормаль берем конечной разностью по heightAt: так landing legs и визуал
    // видят один и тот же итоговый рельеф после pad/blend/offset.
    // Используется: physics Environment.cpp terrainNormal, physics surface/LunarTerrain.cpp generateTerrainMeshPatch.
    const double step = std::max(0.05, mConfig.normalSampleStepM);
    const double hx0 = heightAt(x - step, z);
    const double hx1 = heightAt(x + step, z);
    const double hz0 = heightAt(x, z - step);
    const double hz1 = heightAt(x, z + step);

    const double dhdx = (hx1 - hx0) / (2.0 * step);
    const double dhdz = (hz1 - hz0) / (2.0 * step);

    const math::Vector3 normal{-dhdx, 1.0, -dhdz};
    const double length = normal.norm();
    if (length <= 1.0e-12 || !normal.isFinite()) {
        return math::Vector3::unitY();
    }
    return normal / length;
}

double ProceduralLunarTerrain::smoothstep(double value) {
    const double t = clamp01(value);
    return t * t * (3.0 - 2.0 * t);
}

double ProceduralLunarTerrain::sphereCapHeight(double x, double z, double bodyRadiusM) {
    // Локальная касательная плоскость лежит в точке посадки; sphere cap дает
    // плавное “падение” горизонта из-за кривизны Луны.
    // Используется: physics surface/LunarTerrain.cpp rawHeightUnnormalized.
    const double inside = std::max(bodyRadiusM * bodyRadiusM - x * x - z * z, 0.0);
    return std::sqrt(inside) - bodyRadiusM;
}

double ProceduralLunarTerrain::craterWobble(double craterX, double craterZ, double angle) {
    // Края кратеров слегка неровные, иначе все чаши выглядят слишком математически.
    // Используется: physics surface/LunarTerrain.cpp craterOffset.
    return (
        std::sin(angle * 3.0 + craterX * 0.000031) +
        std::sin(angle * 5.0 + craterZ * 0.000023) +
        std::sin(angle * 9.0 + (craterX - craterZ) * 0.000011) * 0.55) / 2.55;
}

void ProceduralLunarTerrain::generateCraters() {
    mCraters->Clear();

    // Все случайное создается здесь один раз. После конструктора terrain уже
    // не крутит rng, поэтому один seed дает один и тот же рельеф независимо
    // от того, в каком порядке визуал и физика спрашивают heightAt().
    // Используется: physics surface/LunarTerrain.cpp ProceduralLunarTerrain.
    std::mt19937_64 rng(mConfig.craterSeed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    const int baseCount = std::max(0, mConfig.craterCount);
    const auto uniform = [&unit, &rng](double minValue, double maxValue) {
        return minValue + unit(rng) * (maxValue - minValue);
    };

    const auto addRandomCrater =
        [&unit, &rng, &uniform, this](
            double maxDistance,
            double minRadius,
            double maxRadius,
            double minDepthRatio,
            double maxDepthRatio) {

        maxDistance = std::min(maxDistance, mConfig.patchRadiusM * 0.98);
        if (maxDistance <= 1.0) {
            return;
        }

        minRadius = std::max(0.20, std::min(minRadius, maxDistance * 0.40));
        maxRadius = std::max(minRadius, std::min(maxRadius, maxDistance * 0.55));

        const double angle = unit(rng) * 2.0 * kPi;
        const double protectedRadius =
            std::min(maxDistance * 0.88, mConfig.landingPadBlendRadiusM + maxRadius * 0.45);
        const double minDistance2 = protectedRadius * protectedRadius;
        const double maxDistance2 = maxDistance * maxDistance;
        const double distance = std::sqrt(uniform(minDistance2, maxDistance2));
        const double radius = uniform(minRadius, maxRadius);
        const double depth = radius * uniform(minDepthRatio, maxDepthRatio);

        mCraters->Append(Crater{
            std::cos(angle) * distance,
            std::sin(angle) * distance,
            radius,
            depth});
    };

    // Региональные кратеры дают общий лунный силуэт на большом патче.
    for (int i = 0; i < baseCount; ++i) {
        const double craterScale = unit(rng);
        if (craterScale < 0.14) {
            addRandomCrater(
                mConfig.patchRadiusM,
                mConfig.patchRadiusM * 0.030,
                mConfig.patchRadiusM * 0.115,
                0.030,
                0.070);
        } else if (craterScale < 0.58) {
            addRandomCrater(
                mConfig.patchRadiusM,
                mConfig.patchRadiusM * 0.006,
                mConfig.patchRadiusM * 0.032,
                0.055,
                0.120);
        } else {
            addRandomCrater(
                mConfig.patchRadiusM,
                mConfig.patchRadiusM * 0.0012,
                mConfig.patchRadiusM * 0.0085,
                0.045,
                0.150);
        }
    }

    // Локальные кратеры заменяют прежнее вычисление кратеров на лету около посадки:
    // их немного, но они заранее сохранены и поэтому не зависят от порядка запросов.
    const double localFieldRadius = std::min(
        mConfig.patchRadiusM,
        std::max(mConfig.physicalDetailBlendRadiusM + 220.0, mConfig.landingPadBlendRadiusM + 120.0));
    for (int i = 0; i < baseCount * 3; ++i) {
        const double craterScale = unit(rng);
        if (craterScale < 0.52) {
            addRandomCrater(localFieldRadius, 0.65, 3.2, 0.035, 0.095);
        } else if (craterScale < 0.86) {
            addRandomCrater(localFieldRadius, 3.0, 15.0, 0.045, 0.135);
        } else {
            addRandomCrater(localFieldRadius, 14.0, 58.0, 0.035, 0.115);
        }
    }

    // Несколько крупных кратеров вручную: с высоты они дают понятный масштаб.
    mCraters->Append(Crater{-mConfig.patchRadiusM * 0.34,  mConfig.patchRadiusM * 0.22, mConfig.patchRadiusM * 0.135, mConfig.patchRadiusM * 0.012});
    mCraters->Append(Crater{ mConfig.patchRadiusM * 0.28, -mConfig.patchRadiusM * 0.31, mConfig.patchRadiusM * 0.105, mConfig.patchRadiusM * 0.010});
    mCraters->Append(Crater{ mConfig.patchRadiusM * 0.10,  mConfig.patchRadiusM * 0.46, mConfig.patchRadiusM * 0.080, mConfig.patchRadiusM * 0.008});

    // Кратеры вокруг зоны посадки тоже физические: центральная площадка только
    // удерживает чистую точку цели, а рядом уже есть настоящие чаши и валы под ногами.
    mCraters->Append(Crater{ 10.0,  -7.5,  7.8, 0.95});
    mCraters->Append(Crater{-12.5,   9.5,  8.4, 0.85});
    mCraters->Append(Crater{  2.0,  17.5,  6.2, 0.55});
    mCraters->Append(Crater{ 18.0,   3.5,  5.8, 0.48});
    mCraters->Append(Crater{-21.0, -14.0, 11.5, 0.95});
    mCraters->Append(Crater{ 28.0,  18.0, 13.0, 1.10});
    mCraters->Append(Crater{-35.0,  26.0, 18.5, 1.35});
    mCraters->Append(Crater{ 43.0, -22.0, 20.0, 1.55});
    mCraters->Append(Crater{ -6.0,  38.0, 10.5, 0.75});
    mCraters->Append(Crater{ 52.0,  36.0, 24.0, 1.80});
    mCraters->Append(Crater{-62.0, -34.0, 28.0, 2.00});
    mCraters->Append(Crater{ 76.0, -58.0, 34.0, 2.15});

    // Крупные ближние кратеры за кольцами маркера, чтобы масштаб читался рядом с аппаратом.
    mCraters->Append(Crater{ 155.0, -115.0, 58.0, 2.9});
    mCraters->Append(Crater{-290.0,  210.0, 90.0, 4.2});
    mCraters->Append(Crater{ 430.0, -360.0, 130.0, 5.0});
    mCraters->Append(Crater{-720.0, -520.0, 170.0, 6.5});
}

double ProceduralLunarTerrain::rawHeightUnnormalized(double x, double z) const {
    // Итоговая сырая высота = кривизна Луны + физическая детализация рельефа.
    // Дальняя детализация затухает, чтобы ногам не приходилось считать весь горизонт.
    // Используется: physics surface/LunarTerrain.cpp heightAt.
    const double sphericalHeight = sphereCapHeight(x, z, mConfig.bodyRadiusM);
    const double detailFade = physicalDetailFade(x, z);
    if (detailFade <= 0.0) {
        return sphericalHeight;
    }
    return sphericalHeight + detailFade * (craterOffset(x, z) + fineRelief(x, z));
}

double ProceduralLunarTerrain::physicalDetailFade(double x, double z) const {
    // Ближняя зона участвует в физике полностью, дальняя плавно становится
    // гладкой сферой: красиво издалека и устойчиво для контакта рядом.
    // Используется: physics surface/LunarTerrain.cpp rawHeightUnnormalized.
    const double radius = std::sqrt(x * x + z * z);
    if (radius <= mConfig.physicalDetailRadiusM) {
        return 1.0;
    }
    if (radius >= mConfig.physicalDetailBlendRadiusM) {
        return 0.0;
    }

    const double t = (radius - mConfig.physicalDetailRadiusM) /
        std::max(1.0e-6, mConfig.physicalDetailBlendRadiusM - mConfig.physicalDetailRadiusM);
    return 1.0 - smoothstep(t);
}

double ProceduralLunarTerrain::craterOffset(double x, double z) const {
    // Суммируем заранее сгенерированные и вручную расставленные кратеры.
    // Форма кратера: чаша, стенка, вал и слабый ejecta-хвост наружу.
    // Используется: physics surface/LunarTerrain.cpp rawHeightUnnormalized.
    double offset = 0.0;

    for (int i = 0; i < mCraters->GetLength(); ++i) {
        const Crater& crater = mCraters->Get(i);
        const double dx = x - crater.x;
        const double dz = z - crater.z;
        const double influenceRadius = crater.radius * 1.92;
        const double distance2 = dx * dx + dz * dz;

        if (distance2 >= influenceRadius * influenceRadius) {
            continue;
        }

        const double distance = std::sqrt(distance2);
        const double angle = std::atan2(dz, dx);
        const double effectiveRadius = crater.radius * (1.0 + craterWobble(crater.x, crater.z, angle) * 0.055);
        const double t = distance / std::max(effectiveRadius, 1.0e-6);

        if (t < 0.72) {
            const double bowlT = t / 0.72;
            offset -= crater.depth * (1.0 - 0.30 * bowlT * bowlT);
        } else if (t < 1.0) {
            const double wall = (1.0 - t) / 0.28;
            offset -= crater.depth * 0.70 * wall * wall;
        } else if (t < 1.32) {
            const double rimT = (t - 1.0) / 0.32;
            const double rim = std::sin(kPi * rimT);
            offset += crater.depth * 0.36 * rim * rim;
        } else if (t < 1.92) {
            const double ejectaT = (t - 1.32) / 0.60;
            const double streaks = 0.68 + 0.32 * std::sin(angle * 13.0 + crater.x * 0.000019 + crater.z * 0.000017);
            offset += crater.depth * 0.040 * (1.0 - ejectaT) * (1.0 - ejectaT) * streaks;
        }
    }

    return offset;
}

double ProceduralLunarTerrain::fineRelief(double x, double z) const {
    // Мелкий рельеф - это сумма нескольких синусов разных масштабов:
    // выглядит как неровный реголит, но остается быстрым и детерминированным.
    // Используется: physics surface/LunarTerrain.cpp rawHeightUnnormalized.
    if (mConfig.patchRadiusM <= 1.0e-6 || mConfig.reliefStrengthM <= 0.0) {
        return 0.0;
    }

    const double u = x / mConfig.patchRadiusM;
    const double v = z / mConfig.patchRadiusM;
    const double broadValue =
        std::sin(u * 71.0 + v * 17.0) * 0.50 +
        std::sin(u * 29.0 - v * 53.0) * 0.28 +
        std::sin((u + v) * 137.0) * 0.16 +
        std::sin(u * 421.0 + v * 191.0) * 0.055 +
        std::sin(u * 1097.0 - v * 733.0) * 0.030;

    const double pebbleValue =
        std::sin(x * 0.68 + z * 0.21) * 0.32 +
        std::sin(x * 1.35 - z * 0.74) * 0.18 +
        std::sin((x - z) * 2.30) * 0.10 +
        std::sin(x * 4.20 + z * 1.90) * 0.040;

    double fade = std::max(0.0, 1.0 - (x * x + z * z) / (mConfig.patchRadiusM * mConfig.patchRadiusM));
    fade = smoothstep(fade);

    const double broad = broadValue * mConfig.reliefStrengthM;
    const double pebble = pebbleValue * std::min(mConfig.reliefStrengthM, 18.0) * 0.055;
    return (broad + pebble) * fade;
}

double ProceduralLunarTerrain::applyLandingPad(double x, double z, double height) const {
    // Центральная площадка ровная, а blend-кольцо плавно возвращает настоящий terrain,
    // чтобы вблизи цели не было ступеньки под ногами.
    // Используется: physics surface/LunarTerrain.cpp heightAt.
    const double r = std::sqrt(x * x + z * z);

    if (r <= mConfig.landingPadRadiusM) {
        return 0.0;
    }

    if (r >= mConfig.landingPadBlendRadiusM) {
        return height;
    }

    const double t = (r - mConfig.landingPadRadiusM) /
        std::max(1.0e-6, mConfig.landingPadBlendRadiusM - mConfig.landingPadRadiusM);
    return height * smoothstep(t);
}

SurfaceSample sampleTerrainLocal(const TerrainModel& terrain, double x, double z) {
    // Единая точка сэмплинга рельефа для физики/пыли: нормаль нормализуется здесь,
    // чтобы потребители не держали свои маленькие запасные правила.
    // Используется: simulation DustEmissionModel.cpp terrainRoughnessAt, physics surface/LunarTerrain.cpp generateTerrainMeshPatch.
    SurfaceSample sample;
    sample.heightM = terrain.heightAt(x, z);
    sample.normalLocal = terrain.normalAt(x, z);

    const double normalLength = sample.normalLocal.norm();
    if (normalLength <= 1.0e-12 || !sample.normalLocal.isFinite()) {
        sample.normalLocal = math::Vector3::unitY();
    } else {
        sample.normalLocal /= normalLength;
    }

    sample.slopeRad = std::acos(math::clampUnit(math::dot(sample.normalLocal, math::Vector3::unitY())));
    sample.roughness = std::min(1.0, sample.slopeRad / (0.5 * kPi));
    return sample;
}

TerrainMeshPatch generateTerrainMeshPatch(
    const TerrainModel& terrain,
    double centerX,
    double centerZ,
    double sizeM,
    int resolution) {

    // Генерируем regular grid в C++ теми же height/normal функциями, что и физика.
    // Так визуальный terrain совпадает с контактами ног и landing checker-ом.
    // Используется: simulation RealtimeSimulation.cpp terrainMeshPatchLocal.
    if (!std::isfinite(centerX) || !std::isfinite(centerZ) || !std::isfinite(sizeM)) {
        throw std::runtime_error("Terrain mesh patch inputs must be finite.");
    }
    if (sizeM <= 0.0) {
        throw std::runtime_error("Terrain mesh patch size must be positive.");
    }
    if (resolution < 1) {
        throw std::runtime_error("Terrain mesh patch resolution must be at least 1.");
    }

    const std::size_t cells = static_cast<std::size_t>(resolution);
    const std::size_t side = cells + 1U;
    if (side > static_cast<std::size_t>(kMaxTerrainIndex)) {
        throw std::runtime_error("Terrain mesh patch resolution is too large.");
    }

    TerrainMeshPatch patch;
    const double halfSize = sizeM * 0.5;
    const double cellSize = sizeM / static_cast<double>(cells);

    for (std::size_t row = 0; row < side; ++row) {
        const double z = centerZ - halfSize + static_cast<double>(row) * cellSize;
        for (std::size_t col = 0; col < side; ++col) {
            const double x = centerX - halfSize + static_cast<double>(col) * cellSize;
            const SurfaceSample sample = sampleTerrainLocal(terrain, x, z);
            patch.positionsLocal->Append(math::Vector3{x, sample.heightM, z});
            patch.normalsLocal->Append(sample.normalLocal);
        }
    }

    for (std::size_t row = 0; row < cells; ++row) {
        for (std::size_t col = 0; col < cells; ++col) {
            const unsigned int a = static_cast<unsigned int>(row * side + col);
            const unsigned int b = static_cast<unsigned int>(row * side + col + 1U);
            const unsigned int c = static_cast<unsigned int>((row + 1U) * side + col);
            const unsigned int d = static_cast<unsigned int>((row + 1U) * side + col + 1U);

            patch.indices->Append(a);
            patch.indices->Append(c);
            patch.indices->Append(b);
            patch.indices->Append(b);
            patch.indices->Append(c);
            patch.indices->Append(d);
        }
    }

    return patch;
}

} // namespace lunar::physics
