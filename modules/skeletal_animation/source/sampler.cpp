// Sampling helpers implementation; see sampler.hpp for the contract.

#include <engine/skeletal_animation/capabilities.hpp>
#include "math_utils.hpp"
#include "records.hpp"
#include "sampler.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <new>
#include <vector>

namespace engine::skeletal_animation
{

std::uint32_t findLeftKey(const AnimationKeyframe *keys, std::uint32_t keyCount, float sampleTime,
    std::uint32_t *cursor, std::uint32_t maximumCursorWalk) noexcept
{
    // Guard against an empty track: `keyCount - 1u` below would wrap to
    // 0xffffffff, and both the cursor walk and the binary search would hand
    // back a wild index for the caller to dereference. Clip creation rejects
    // zero-key tracks, so this is defense-in-depth; callers must not index
    // `keys` with the result when keyCount is zero.
    if (keyCount == 0u)
        return 0u;
    std::uint32_t leftIndex = cursor != nullptr ? *cursor : invalidKeyframeCursor;
    if (leftIndex < keyCount - 1u)
    {
        if (sampleTime >= keys[leftIndex].timeSeconds && sampleTime < keys[leftIndex + 1u].timeSeconds)
            return leftIndex;

        std::uint32_t steps = 0;
        if (sampleTime >= keys[leftIndex + 1u].timeSeconds)
        {
            while (leftIndex + 1u < keyCount - 1u && sampleTime >= keys[leftIndex + 1u].timeSeconds
                && steps < maximumCursorWalk)
            {
                ++leftIndex;
                ++steps;
            }
        }
        else
        {
            while (leftIndex > 0u && sampleTime < keys[leftIndex].timeSeconds && steps < maximumCursorWalk)
            {
                --leftIndex;
                ++steps;
            }
        }
        if (sampleTime >= keys[leftIndex].timeSeconds && sampleTime < keys[leftIndex + 1u].timeSeconds)
        {
            if (cursor != nullptr)
                *cursor = leftIndex;
            return leftIndex;
        }
    }

    const auto upper = std::upper_bound(keys, keys + keyCount, sampleTime,
        [](float value, const AnimationKeyframe &key) { return value < key.timeSeconds; });
    // sampleTime below keys[0] would make upper == keys; the caller clamps
    // that case away, and the clamp here keeps a future producer of the
    // contract from walking into keys[-1] (0xFFFFFFFF) one call later.
    leftIndex = upper == keys ? 0u : static_cast<std::uint32_t>((upper - keys) - 1);
    if (cursor != nullptr)
        *cursor = leftIndex;
    return leftIndex;
}

bool sampleClipInternal(const ClipRecord &clipRecord, const SkeletonRecord &skeleton, float time, bool looping,
    JointDescription *output, std::uint32_t capacity, AnimationError *error,
    std::vector<std::uint32_t> *trackCursors, std::uint32_t maximumCursorWalk) noexcept
{
    if (error != nullptr)
        *error = AnimationError::None;

    const auto       &bindPose   = skeleton.bindPose;
    const std::uint32_t jointCount = static_cast<std::uint32_t>(bindPose.size());
    // Capacity is the only BufferTooSmall condition; a null output pointer is
    // an invalid description, matching the taxonomy every sibling operation
    // in this module reports (blendPoses, buildInverseBindPose, root motion).
    if (output == nullptr)
    {
        if (error != nullptr)
            *error = AnimationError::InvalidDescription;
        return false;
    }
    if (capacity < jointCount)
    {
        if (error != nullptr)
            *error = AnimationError::BufferTooSmall;
        return false;
    }
    if (!std::isfinite(time))
    {
        if (error != nullptr)
            *error = AnimationError::InvalidDescription;
        return false;
    }
    // Tracks are sorted by joint index, so compatibility is an O(1) check.
    if (!clipRecord.tracks.empty() && clipRecord.tracks.back().jointIndex >= jointCount)
    {
        if (error != nullptr)
            *error = AnimationError::IncompatibleSkeleton;
        return false;
    }

    std::copy(bindPose.begin(), bindPose.end(), output);
    float sampleTime = time;
    if (looping)
    {
        sampleTime = std::fmod(sampleTime, clipRecord.duration);
        if (sampleTime < 0.0f)
            sampleTime += clipRecord.duration;
    }
    else
        sampleTime = std::clamp(sampleTime, 0.0f, clipRecord.duration);

    const bool useCursors = trackCursors != nullptr && trackCursors->size() == clipRecord.tracks.size();
    for (std::size_t trackIndex = 0; trackIndex < clipRecord.tracks.size(); ++trackIndex)
    {
        const ClipTrack &track = clipRecord.tracks[trackIndex];
        const auto *keys = clipRecord.keyframes.data() + track.firstKeyframe;
        const auto keyCount = track.keyframeCount;
        auto *cursor = useCursors ? &(*trackCursors)[trackIndex] : nullptr;
        Pose &pose = output[track.jointIndex];
        const std::int32_t parentIndex = pose.parentIndex;

        // A zero-key track has nothing to sample: the bind pose copied above
        // stays in place for this joint. createClipImpl rejects zero-key
        // tracks, so this guard only protects a future producer of
        // ClipRecord from reading keys[0] out of bounds below.
        if (keyCount == 0u)
            continue;

        if (keyCount == 1u || sampleTime <= keys[0].timeSeconds)
        {
            copyKeyframe(keys[0], parentIndex, pose);
            if (cursor != nullptr)
                *cursor = 0u;
            continue;
        }
        if (sampleTime >= keys[keyCount - 1u].timeSeconds)
        {
            copyKeyframe(keys[keyCount - 1u], parentIndex, pose);
            if (cursor != nullptr)
                *cursor = keyCount - 2u;
            continue;
        }

        const std::uint32_t leftIndex = findLeftKey(keys, keyCount, sampleTime, cursor, maximumCursorWalk);
        const AnimationKeyframe &left  = keys[leftIndex];
        const AnimationKeyframe &right = keys[leftIndex + 1u];
        const std::size_t intervalIndex = static_cast<std::size_t>(track.firstKeyframe) + leftIndex + 1u;
        const float inverseInterval = clipRecord.inverseIntervals[intervalIndex];
        const float t = inverseInterval > 0.0f
            ? (sampleTime - left.timeSeconds) * inverseInterval
            : 0.5f; // degenerate interval: split the keyframe pair evenly
        const QuaternionInterval *rotationInterval = track.rotationDataOffset != invalidKeyframeCursor
            ? &clipRecord.rotationIntervals[static_cast<std::size_t>(track.rotationDataOffset) + leftIndex + 1u]
            : nullptr;
        interpolateKeyframes(left, right, t, track.interpolation, rotationInterval, parentIndex, pose);
    }
    return true;
}

bool extractRootMotionInternal(const ClipRecord &clip, const SkeletonRecord &skeleton, std::uint32_t rootJoint,
    float startTime, float endTime, bool looping, float outTranslation[3], float outRotation[4],
    AnimationError *error) noexcept
{
    if (error != nullptr)
        *error = AnimationError::None;
    if (outTranslation == nullptr || outRotation == nullptr || !std::isfinite(startTime)
        || !std::isfinite(endTime))
    {
        if (error != nullptr)
            *error = AnimationError::InvalidDescription;
        return false;
    }

    const std::uint32_t jointCount = static_cast<std::uint32_t>(skeleton.bindPose.size());
    if (rootJoint >= jointCount)
    {
        if (error != nullptr)
            *error = AnimationError::InvalidDescription;
        return false;
    }
    if (skeleton.bindPose[rootJoint].parentIndex != -1)
    {
        if (error != nullptr)
            *error = AnimationError::InvalidDescription;
        return false;
    }

    // A scratch buffer bounded by the joint count; declaring it inside the
    // function keeps root-motion extraction free of any allocation in the
    // success path of `sampleClipInternal`. The vector is reused across the
    // two samples below.
    try
    {
        // One scratch buffer serves both samples: the start root pose is
        // copied out (a Pose is a small POD) before the buffer is reused,
        // halving the allocations of every root-motion extraction.
        std::vector<Pose> poses(jointCount);
        // `maximumCursorWalk` is unused here because we sample without cursors.
        if (!sampleClipInternal(clip, skeleton, startTime, looping, poses.data(), jointCount, error, nullptr, 0))
            return false;
        const Pose start = poses[rootJoint];
        if (!sampleClipInternal(clip, skeleton, endTime, looping, poses.data(), jointCount, error, nullptr, 0))
            return false;
        const Pose &end = poses[rootJoint];
        if (!finitePose(start) || !finitePose(end))
        {
            if (error != nullptr)
                *error = AnimationError::InvalidDescription;
            return false;
        }

        float inverseStart[4];
        conjugateQuaternion(start.rotation, inverseStart);
        normalizeQuaternion(inverseStart);
        const float delta[3] = {end.translation[0] - start.translation[0],
            end.translation[1] - start.translation[1], end.translation[2] - start.translation[2]};
        float rotated[3];
        // The shared quaternion-vector rotation produces the same result as the
        // explicit formula previously inlined here, for unit quaternions.
        rotateVector(inverseStart, delta, rotated);
        float rotationDelta[4]{};
        multiplyQuaternion(inverseStart, end.rotation, rotationDelta);
        normalizeQuaternion(rotationDelta);
        for (float value : rotated)
        {
            if (!std::isfinite(value))
            {
                if (error != nullptr)
                    *error = AnimationError::InvalidDescription;
                return false;
            }
        }
        for (float value : rotationDelta)
        {
            if (!std::isfinite(value))
            {
                if (error != nullptr)
                    *error = AnimationError::InvalidDescription;
                return false;
            }
        }
        std::copy(rotated, rotated + 3, outTranslation);
        std::copy(rotationDelta, rotationDelta + 4, outRotation);
        return true;
    }
    catch (const std::bad_alloc &)
    {
        if (error != nullptr)
            *error = AnimationError::CapacityExceeded;
        return false;
    }
}

} // namespace engine::skeletal_animation
