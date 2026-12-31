#include "estimate/TakeoffScene.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace {

// The picture is a new keyframe once the drone has moved this far from the last one that stayed.
inline constexpr double kKeyframeStepPx = 0.35;
inline constexpr size_t kMaxKeyframes = 24;
// The first pictures are solved with more steps than one: there is nothing to start from.
inline constexpr size_t kFirstKeyframes = 3;
inline constexpr int kFirstSteps = 4;

// The errors of the points are for the most part steady, so the place jumps from picture to picture
// less than they would let it: three times in the swinging flight 1717670088380.
inline constexpr double kVarianceShare = 1.0 / 8.0;

// The climb itself takes the lowest points out of the picture for good.
inline constexpr uint64_t kForgetAfterUs = 2000000;

std::unordered_map<TrackId, PicturePlace> placesIn(const std::vector<TrackedPoint>& cloud, const PicturePlace& center) {
    std::unordered_map<TrackId, PicturePlace> places;
    places.reserve(cloud.size());
    for (const TrackedPoint& point : cloud) {
        places.emplace(point.id, PicturePlace{ point.x - center.x, point.y - center.y });
    }
    return places;
}

double farthestBetween(const MotionValues& a, const MotionValues& b) {
    double farthest = 0.0;
    for (const MotionChannel channel : { MotionChannel::Height, MotionChannel::Sideways, MotionChannel::Forward }) {
        farthest = std::max(farthest, std::fabs(valueOf(a, channel) - valueOf(b, channel)));
    }
    return farthest;
}

} // namespace

TakeoffScene::TakeoffScene(const PicturePlace& center, const std::vector<TrackedPoint>& resting) : center_(center) {
    scene_.points.reserve(resting.size());
    for (const TrackedPoint& point : resting) {
        scene_.points.push_back({ point.id, { point.x - center.x, point.y - center.y }, kUsualInverseDepth, 0, {} });
    }
}

void TakeoffScene::observe(
    uint64_t timestampUs, const std::vector<TrackedPoint>& cloud, const SentTilt& sent, std::optional<double> heightPx) {
    motion_ = {};
    motion_.pointsUsed = static_cast<uint32_t>(noteSeen(timestampUs, cloud));
    forgetLongLost(timestampUs);
    if (motion_.pointsUsed < kMinScenePoints) {
        return;
    }
    addPicture(cloud, sent, heightPx);
    const int steps = scene_.keyframes.size() <= kFirstKeyframes ? kFirstSteps : 1;
    for (int step = 0; step < steps; ++step) {
        if (!solver_.improve(scene_)) {
            return;
        }
    }
    motion_.residualPx = solver_.residualPx();
    motion_.values = scene_.keyframes.back().motion;
    for (size_t channel = 0; channel < kMotionChannels.size(); ++channel) {
        motion_.variance[channel] = kVarianceShare * solver_.newestVariance(channel);
    }
    motion_.valid = true;
    if (lastUs_ != 0) {
        learnNoise(static_cast<double>(timestampUs - lastUs_) / 1.0e6);
    }
    lastUs_ = timestampUs;
}

void TakeoffScene::learnNoise(double seconds) {
    const Keyframe& newest = scene_.keyframes.back();
    const CameraPose pose(newest.motion, MotionValues{});
    for (size_t index = 0; index < scene_.points.size(); ++index) {
        const PicturePlace& seen = newest.seen[index];
        if (isSeen(seen)) {
            LearntPoint& point = scene_.points[index];
            const PicturePlace expected = pose.see(scene_.rayOf(point), point.inverseDepth);
            point.noise.add(std::hypot(seen.x - expected.x, seen.y - expected.y), seconds);
        }
    }
}

Scene TakeoffScene::seenFrom(const std::vector<TrackedPoint>& cloud) const {
    Scene scene;
    scene.center = center_;
    scene.origin = motion_.values;
    const CameraPose pose(motion_.values, MotionValues{});
    const auto places = placesIn(cloud, center_);
    for (const LearntPoint& point : scene_.points) {
        const Vector3 ray = scene_.rayOf(point);
        const double depth = pose.depthOf(ray, point.inverseDepth);
        if (!(depth > 0.0)) {
            continue;
        }
        const auto found = places.find(point.id);
        const PicturePlace seen = found != places.end() ? found->second : pose.see(ray, point.inverseDepth);
        scene.points.push_back({ point.id, levelRay(seen, motion_.values), point.inverseDepth / depth, point.noise });
    }
    return scene;
}

size_t TakeoffScene::noteSeen(uint64_t timestampUs, const std::vector<TrackedPoint>& cloud) {
    const auto places = placesIn(cloud, center_);
    size_t seen = 0;
    for (LearntPoint& point : scene_.points) {
        if (places.contains(point.id)) {
            point.lastSeenUs = timestampUs;
            ++seen;
        }
    }
    return seen;
}

void TakeoffScene::forgetLongLost(uint64_t timestampUs) {
    size_t kept = 0;
    for (size_t index = 0; index < scene_.points.size(); ++index) {
        if (timestampUs - scene_.points[index].lastSeenUs > kForgetAfterUs) {
            continue;
        }
        scene_.points[kept] = scene_.points[index];
        for (Keyframe& keyframe : scene_.keyframes) {
            keyframe.seen[kept] = keyframe.seen[index];
        }
        ++kept;
    }
    scene_.points.resize(kept);
    for (Keyframe& keyframe : scene_.keyframes) {
        keyframe.seen.resize(kept);
    }
}

void TakeoffScene::addPicture(
    const std::vector<TrackedPoint>& cloud, const SentTilt& sent, std::optional<double> heightPx) {
    Keyframe picture;
    if (!scene_.keyframes.empty()) {
        picture.motion = scene_.keyframes.back().motion;
    }
    const MotionValues before = picture.motion;
    valueOf(picture.motion, MotionChannel::Roll) = sent.rollDegrees;
    valueOf(picture.motion, MotionChannel::Pitch) = sent.pitchDegrees;
    if (heightPx) {
        valueOf(picture.motion, MotionChannel::Height) = *heightPx;
    }
    picture.headingDegrees = scene_.keyframes.empty() ? 0.0 : headingAfter(before, picture.motion);
    picture.sent = sent;
    picture.heightPx = heightPx;
    const auto places = placesIn(cloud, center_);
    picture.seen.reserve(scene_.points.size());
    for (const LearntPoint& point : scene_.points) {
        const auto found = places.find(point.id);
        picture.seen.push_back(found == places.end() ? kUnseen : found->second);
    }

    if (!scene_.keyframes.empty() && !newestStays_) {
        scene_.keyframes.pop_back();
    }
    scene_.keyframes.push_back(std::move(picture));
    thinOut();
    const std::vector<Keyframe>& kept = scene_.keyframes;
    newestStays_ = kept.size() < 2 || farthestBetween(kept.back().motion, kept[kept.size() - 2].motion) >= kKeyframeStepPx;
}

// Drops the keyframe whose neighbours are the closest together. Those that carry the scale stay.
void TakeoffScene::thinOut() {
    if (scene_.keyframes.size() <= kMaxKeyframes) {
        return;
    }
    size_t least = 0;
    double closest = 0.0;
    for (size_t index = 1; index + 1 < scene_.keyframes.size(); ++index) {
        if (scene_.keyframes[index].heightPx) {
            continue;
        }
        const double gap = farthestBetween(scene_.keyframes[index - 1].motion, scene_.keyframes[index + 1].motion);
        if (least == 0 || gap < closest) {
            least = index;
            closest = gap;
        }
    }
    if (least != 0) {
        scene_.keyframes.erase(scene_.keyframes.begin() + static_cast<std::ptrdiff_t>(least));
    }
}
