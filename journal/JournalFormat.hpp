#pragma once

#include <cstdint>

// Flight journal: the raw record of what the plant saw and sent, for code only (replay,
// describe, analyze). Little-endian, packed. The file starts with JournalFileHeader and
// continues with records: JournalRecordHeader followed by `bytes` of payload.
// Strings in payloads are uint16 length + UTF-8 bytes, no terminator.
// analysis/flightlog/journal.py mirrors this layout; change both together and bump the version.

inline constexpr char kJournalMagic[4] = { 'B', 'P', 'L', 'J' };
inline constexpr uint16_t kJournalVersion = 5;
// Version 1 lacks the flight ending, version 2 the scene anchor and the motion channels; readers
// still accept them.
inline constexpr uint16_t kJournalOldestVersion = 1;
inline constexpr const char* kJournalFileName = "journal.bin";

enum class JournalKind : uint16_t {
    // u64 sessionId, string experiment, string model JSON that the flight starts with.
    Session = 1,
    // u64 flightId: the estimator's flight tag.
    FlightStart = 2,
    // string name, string intent.
    PhaseStart = 3,
    // string text: what a phase noticed or decided.
    Event = 4,
    // JournalCloudHead, then pointCount x JournalPoint.
    Cloud = 5,
    // JournalVertical: the estimator report the plant acted on after this cloud.
    Vertical = 6,
    // No payload: the vertical estimator was restarted (new scale).
    VerticalRestart = 7,
    // JournalStick: a stick written to the controller.
    Stick = 8,
    // u8 JournalOutcome, string phase, string message, u8 JournalEnding (version 2).
    FlightEnd = 9,
    // No payload: the scene was anchored on the pictures before this record.
    SceneAnchor = 10,
    // JournalMotion: all motion channels of the last cloud, from the anchor on.
    Motion = 11,
};

enum class JournalOutcome : uint8_t {
    Completed = 0,
    Failed = 1,
    Aborted = 2,
};

// How the throttle came down at the end of a flight.
enum class JournalEnding : uint8_t {
    // A version 1 journal: not recorded.
    Unknown = 0,
    // The landing phase finished.
    Landed = 1,
    // Ctrl+C, a lost plant channel or a failed landing: the throttle was cut.
    Cut = 2,
};

enum JournalVerticalFlag : uint8_t {
    kVerticalHeightValid = 1 << 0,
    kVerticalSpeedValid = 1 << 1,
    kVerticalZeroMotion = 1 << 2,
    kVerticalRotation = 1 << 3,
    kVerticalLowInformation = 1 << 4,
};

#pragma pack(push, 1)

struct JournalFileHeader {
    char magic[4];
    uint16_t version;
    uint16_t reserved;
};

struct JournalRecordHeader {
    uint16_t kind;
    uint16_t reserved;
    uint32_t bytes;
    // Host QPC time of the plant tick, microseconds.
    uint64_t tUs;
};

struct JournalCloudHead {
    uint64_t sequence;
    uint64_t captureTimestampUs;
    uint16_t matrixWidth;
    uint16_t matrixHeight;
    // The throttle handed to the vertical estimator with this cloud (the last one commanded).
    uint16_t throttle;
    uint16_t pointCount;
};

struct JournalPoint {
    uint64_t id;
    float x;
    float y;
    float trackError;
};

struct JournalVertical {
    uint64_t sequence;
    uint64_t measurementTimestampUs;
    double heightPx;
    double speedPxPerSecond;
    float quality;
    uint16_t throttle;
    uint16_t heightPointsUsed;
    uint16_t speedFramesUsed;
    uint16_t speedPointsUsed;
    uint16_t normalizationVersion;
    uint8_t flags;
    uint8_t heightReason;
    uint8_t speedReason;
    uint8_t reserved[3];
};

struct JournalMotion {
    uint64_t sequence;
    // MotionChannel in its order. Version 4 had no yaw; version 3 had height, sideways, roll and a
    // reserved field instead.
    double heightPx;
    double sidewaysPx;
    double forwardPx;
    double rollDegrees;
    double pitchDegrees;
    double yawDegrees;
    float residualPx;
    uint16_t pointsUsed;
    uint8_t valid;
    uint8_t reserved;
};

struct JournalStick {
    uint16_t throttle;
    uint16_t yaw;
    uint16_t pitch;
    uint16_t roll;
    uint8_t flightMode;
    uint8_t reserved;
};

#pragma pack(pop)

static_assert(sizeof(JournalFileHeader) == 8);
static_assert(sizeof(JournalRecordHeader) == 16);
static_assert(sizeof(JournalCloudHead) == 24);
static_assert(sizeof(JournalPoint) == 20);
static_assert(sizeof(JournalVertical) == 52);
static_assert(sizeof(JournalMotion) == 64);
static_assert(sizeof(JournalStick) == 10);
