#include "estimate/PictureMotion.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <unordered_map>

namespace {

inline constexpr size_t kChannels = kMotionChannels.size();
// Errors up to this are the noise of the points; beyond it a point counts less and less.
inline constexpr double kTrustedErrorPx = 0.3;
inline constexpr int kMaxIterations = 20;
// The search ends when no channel moves farther than this in a step, px or degrees.
inline constexpr double kSettledStep = 1.0e-4;
inline constexpr double kDifferenceStep = 1.0e-3;
inline constexpr double kSingularPivot = 1.0e-9;
// Weight of the expected heading, 1/degree^2: it leaves the points a correction
// with a time constant of one to four seconds, the faster the more far points there are.
inline constexpr double kHeadingTrust = 5.0e4;
inline constexpr double kRadian = std::numbers::pi / 180.0;

// Axes: x right, y down, z ahead.
using Vector = std::array<double, 3>;
using Matrix = std::array<Vector, 3>;

Vector operator*(const Matrix& m, const Vector& v) {
    Vector out{};
    for (size_t row = 0; row < 3; ++row) {
        out[row] = m[row][0] * v[0] + m[row][1] * v[1] + m[row][2] * v[2];
    }
    return out;
}

Matrix operator*(const Matrix& a, const Matrix& b) {
    Matrix out{};
    for (size_t row = 0; row < 3; ++row) {
        for (size_t column = 0; column < 3; ++column) {
            out[row][column] = a[row][0] * b[0][column] + a[row][1] * b[1][column] + a[row][2] * b[2][column];
        }
    }
    return out;
}

// What a camera sees in its own axes after it has turned: right side down about z, nose down about
// x, to the right about y.
Matrix afterRoll(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { c, s, 0.0 }, { -s, c, 0.0 }, { 0.0, 0.0, 1.0 } } };
}

Matrix afterNoseDown(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { 1.0, 0.0, 0.0 }, { 0.0, c, -s }, { 0.0, s, c } } };
}

Matrix afterTurnRight(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { c, 0.0, -s }, { 0.0, 1.0, 0.0 }, { s, 0.0, c } } };
}

// Where the camera stands and looks after the drone's motion.
class CameraPose {
public:
    explicit CameraPose(const MotionValues& motion) {
        const auto of = [&motion](MotionChannel channel) { return motion[static_cast<size_t>(channel)]; };
        const Matrix toLevel = afterNoseDown(kCamera.uptiltDegrees);
        const Matrix toCamera = afterNoseDown(-kCamera.uptiltDegrees);
        const Matrix attitude = afterRoll(of(MotionChannel::Roll)) * afterNoseDown(of(MotionChannel::Pitch)) *
            afterTurnRight(of(MotionChannel::Yaw));
        turn_ = toCamera * attitude * toLevel;
        const Vector way{ of(MotionChannel::Sideways), -of(MotionChannel::Height), of(MotionChannel::Forward) };
        shift_ = toCamera * attitude * way;
    }

    PicturePlace see(const ScenePoint& point) const {
        const double focal = kCamera.focalPx;
        const Vector turned = turn_ * Vector{ point.reference.x / focal, point.reference.y / focal, 1.0 };
        const double depth = turned[2] - point.inverseDepth * shift_[2];
        return {
            focal * (turned[0] - point.inverseDepth * shift_[0]) / depth,
            focal * (turned[1] - point.inverseDepth * shift_[1]) / depth,
        };
    }

private:
    Matrix turn_{};
    Vector shift_{};
};

struct Sighting {
    const ScenePoint* point = nullptr;
    PicturePlace seen;
};

std::vector<Sighting> sightingsOf(const Scene& scene, const std::vector<TrackedPoint>& cloud) {
    std::unordered_map<TrackId, const TrackedPoint*> seen;
    seen.reserve(cloud.size());
    for (const TrackedPoint& point : cloud) {
        seen.emplace(point.id, &point);
    }
    std::vector<Sighting> sightings;
    sightings.reserve(scene.points.size());
    for (const ScenePoint& point : scene.points) {
        if (const auto found = seen.find(point.id); found != seen.end()) {
            sightings.push_back({ &point, { found->second->x - scene.center.x, found->second->y - scene.center.y } });
        }
    }
    return sightings;
}

double trustIn(double errorPx) {
    return errorPx <= kTrustedErrorPx ? 1.0 : kTrustedErrorPx / errorPx;
}

// Weighted normal equations of a step from the present motion.
struct Normal {
    std::array<std::array<double, kChannels + 1>, kChannels> rows{};
    double energy = 0.0;
    double weights = 0.0;

    void add(const std::array<double, kChannels>& perUnit, double error, double weight) {
        for (size_t row = 0; row < kChannels; ++row) {
            for (size_t column = 0; column < kChannels; ++column) {
                rows[row][column] += weight * perUnit[row] * perUnit[column];
            }
            rows[row][kChannels] += weight * perUnit[row] * error;
        }
        energy += weight * error * error;
        weights += weight;
    }
};

double expectedHeading(const MotionValues& before, const MotionValues& now) {
    const auto at = [](const MotionValues& motion, MotionChannel channel) { return motion[static_cast<size_t>(channel)]; };
    const double roll = (at(before, MotionChannel::Roll) + at(now, MotionChannel::Roll)) / 2.0;
    const double noseUp = at(before, MotionChannel::Pitch) - at(now, MotionChannel::Pitch);
    return at(before, MotionChannel::Yaw) + std::sin(roll * kRadian) * noseUp;
}

Normal normalAt(const std::vector<Sighting>& sightings, const MotionValues& motion, const MotionValues& before) {
    const CameraPose pose(motion);
    std::vector<CameraPose> nudged;
    nudged.reserve(kChannels);
    for (size_t index = 0; index < kChannels; ++index) {
        MotionValues moved = motion;
        moved[index] += kDifferenceStep;
        nudged.emplace_back(moved);
    }
    Normal normal;
    for (const Sighting& sighting : sightings) {
        const PicturePlace expected = pose.see(*sighting.point);
        std::array<double, kChannels> across{};
        std::array<double, kChannels> down{};
        for (size_t index = 0; index < kChannels; ++index) {
            const PicturePlace place = nudged[index].see(*sighting.point);
            across[index] = (place.x - expected.x) / kDifferenceStep;
            down[index] = (place.y - expected.y) / kDifferenceStep;
        }
        const double errorX = sighting.seen.x - expected.x;
        const double errorY = sighting.seen.y - expected.y;
        const double weight = trustIn(std::hypot(errorX, errorY));
        normal.add(across, errorX, weight);
        normal.add(down, errorY, weight);
    }
    constexpr size_t yaw = static_cast<size_t>(MotionChannel::Yaw);
    normal.rows[yaw][yaw] += kHeadingTrust;
    normal.rows[yaw][kChannels] += kHeadingTrust * (expectedHeading(before, motion) - motion[yaw]);
    return normal;
}

// Gaussian elimination with pivoting. False when the points do not tell the channels apart.
bool solve(Normal& normal, MotionValues& step) {
    auto& rows = normal.rows;
    for (size_t column = 0; column < kChannels; ++column) {
        size_t pivot = column;
        for (size_t row = column + 1; row < kChannels; ++row) {
            if (std::fabs(rows[row][column]) > std::fabs(rows[pivot][column])) {
                pivot = row;
            }
        }
        if (std::fabs(rows[pivot][column]) < kSingularPivot) {
            return false;
        }
        std::swap(rows[column], rows[pivot]);
        for (size_t row = 0; row < kChannels; ++row) {
            if (row == column) {
                continue;
            }
            const double factor = rows[row][column] / rows[column][column];
            for (size_t at = column; at <= kChannels; ++at) {
                rows[row][at] -= factor * rows[column][at];
            }
        }
    }
    for (size_t index = 0; index < kChannels; ++index) {
        step[index] = rows[index][kChannels] / rows[index][index];
    }
    return true;
}

} // namespace

ScenePoint scenePointFrom(TrackId id, const PicturePlace& onGround, const PicturePlace& reference, double heightPx) {
    const double uptilt = kCamera.uptiltDegrees * kRadian;
    const double perDepth = kCamera.focalPx * std::cos(uptilt) + onGround.y * std::sin(uptilt);
    return { id, reference, (reference.y - onGround.y) / (heightPx * perDepth) };
}

PictureMotion solveMotion(const Scene& scene, const std::vector<TrackedPoint>& cloud, const MotionValues& before) {
    PictureMotion motion;
    motion.values = before;
    const std::vector<Sighting> sightings = sightingsOf(scene, cloud);
    motion.pointsUsed = static_cast<uint32_t>(sightings.size());
    if (motion.pointsUsed < kMinScenePoints) {
        return motion;
    }
    for (int iteration = 0; iteration < kMaxIterations; ++iteration) {
        Normal normal = normalAt(sightings, motion.values, before);
        MotionValues step{};
        motion.residualPx = std::sqrt(normal.energy / normal.weights);
        if (!solve(normal, step)) {
            return motion;
        }
        double farthest = 0.0;
        for (size_t index = 0; index < kChannels; ++index) {
            motion.values[index] += step[index];
            farthest = std::max(farthest, std::fabs(step[index]));
        }
        if (!std::isfinite(farthest)) {
            motion.values = before;
            return motion;
        }
        if (farthest < kSettledStep) {
            break;
        }
    }
    motion.valid = true;
    return motion;
}
