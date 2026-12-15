#include "usb_link/framing.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

namespace {

constexpr char kFixtureSecret[] = "fixture-only-secret-not-for-robots-2026";

struct Vector {
    std::string name;
    usb_link::Record record;
    std::vector<uint8_t> frame;
};

uint8_t hex_nibble(char value) {
    if (value >= '0' && value <= '9') return static_cast<uint8_t>(value - '0');
    if (value >= 'a' && value <= 'f') return static_cast<uint8_t>(value - 'a' + 10);
    if (value >= 'A' && value <= 'F') return static_cast<uint8_t>(value - 'A' + 10);
    return 0;
}

std::vector<uint8_t> from_hex(const std::string& text) {
    std::vector<uint8_t> result;
    if (text.size() % 2) return result;
    for (size_t i = 0; i < text.size(); i += 2)
        result.push_back(static_cast<uint8_t>((hex_nibble(text[i]) << 4) | hex_nibble(text[i + 1])));
    return result;
}

std::vector<Vector> load_vectors() {
    std::ifstream input("../../tests/fixtures/usb_link/vectors.tsv");
    EXPECT_TRUE(input.good()) << "run pio test from firmware/esp32_mecanum_controller";
    std::vector<Vector> result;
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::stringstream fields(line);
        std::array<std::string, 6> field;
        for (auto& value : field) std::getline(fields, value, '|');
        if (field[5].empty()) continue;
        Vector vector;
        vector.name = field[0];
        vector.record.channel = static_cast<usb_link::Channel>(std::stoi(field[1]));
        vector.record.epoch = static_cast<uint32_t>(std::stoul(field[2], nullptr, 16));
        vector.record.seq = static_cast<uint32_t>(std::stoul(field[3], nullptr, 16));
        const auto payload = from_hex(field[4]);
        vector.record.length = static_cast<uint16_t>(payload.size());
        std::copy(payload.begin(), payload.end(), vector.record.payload);
        vector.record.authenticated = vector.name != "discovery_caps";
        vector.frame = from_hex(field[5]);
        result.push_back(vector);
    }
    return result;
}

const Vector& find_vector(const std::vector<Vector>& vectors, const std::string& name) {
    const auto found = std::find_if(vectors.begin(), vectors.end(), [&](const Vector& vector) {
        return vector.name == name;
    });
    if (found == vectors.end()) throw std::runtime_error("missing fixture vector: " + name);
    return *found;
}

TEST(UsbFraming, CrossLanguageVectors) {
    const auto vectors = load_vectors();
    const auto key = drive_link::HmacSha256(kFixtureSecret);
    for (const auto& vector : vectors) {
        if (vector.name == "negative_bad_tag") continue;
        uint8_t encoded[usb_link::kMaxEncodedFrame]{};
        const size_t size = vector.name == "discovery_caps"
                                ? usb_link::encode_discovery_record(
                                      vector.record, encoded, sizeof(encoded))
                                : usb_link::encode_record(
                                      vector.record, key, encoded, sizeof(encoded));
        ASSERT_EQ(size, vector.frame.size()) << vector.name;
        EXPECT_TRUE(std::equal(vector.frame.begin(), vector.frame.end(), encoded)) << vector.name;

        usb_link::Decoder decoder(&key, vector.record.epoch, vector.record.seq - 1);
        std::vector<usb_link::Record> decoded;
        decoder.feed(vector.frame.data(), vector.frame.size(), [&](const usb_link::Record& record) {
            decoded.push_back(record);
        });
        ASSERT_EQ(decoded.size(), 1u) << vector.name;
        EXPECT_EQ(decoded.front().channel, vector.record.channel) << vector.name;
        EXPECT_EQ(decoded.front().epoch, vector.record.epoch) << vector.name;
        EXPECT_EQ(decoded.front().seq, vector.record.seq) << vector.name;
        EXPECT_EQ(decoded.front().length, vector.record.length) << vector.name;
        EXPECT_TRUE(std::equal(vector.record.payload,
                               vector.record.payload + vector.record.length,
                               decoded.front().payload)) << vector.name;
    }
}

TEST(UsbFraming, PartialCoalescedGarbageAndTimeoutReset) {
    const auto vectors = load_vectors();
    const auto& first = find_vector(vectors, "python_to_cpp");
    const auto& second = find_vector(vectors, "cpp_to_python");
    const auto key = drive_link::HmacSha256(kFixtureSecret);

    for (size_t split = 0; split <= first.frame.size(); ++split) {
        usb_link::Decoder decoder(&key);
        std::vector<usb_link::Record> decoded;
        auto callback = [&](const usb_link::Record& record) { decoded.push_back(record); };
        decoder.feed(first.frame.data(), split, callback);
        decoder.feed(first.frame.data() + split, first.frame.size() - split, callback);
        ASSERT_EQ(decoded.size(), 1u);
        EXPECT_EQ(decoded.front().seq, first.record.seq);
    }

    usb_link::Decoder decoder(&key, first.record.epoch);
    std::vector<usb_link::Record> decoded;
    auto callback = [&](const usb_link::Record& record) { decoded.push_back(record); };
    const std::array<uint8_t, 4> boot_text{{'b', 'o', 'o', 't'}};
    decoder.feed(boot_text.data(), boot_text.size(), callback);
    const uint8_t delimiter = 0;
    decoder.feed(&delimiter, 1, callback);
    decoder.feed(first.frame.data(), first.frame.size(), callback);
    decoder.feed(second.frame.data(), second.frame.size(), callback);
    ASSERT_EQ(decoded.size(), 2u);
    EXPECT_EQ(decoded[0].seq, first.record.seq);
    EXPECT_EQ(decoded[1].seq, second.record.seq);

    decoder.reset_partial();
    decoded.clear();
    decoder.feed(first.frame.data(), first.frame.size() / 2, callback);
    decoder.reset_partial();
    decoder.feed(first.frame.data() + first.frame.size() / 2,
                 first.frame.size() - first.frame.size() / 2, callback);
    EXPECT_TRUE(decoded.empty());

    uint8_t raw[usb_link::kMaxRawRecord]{};
    size_t raw_size = 0;
    ASSERT_TRUE(usb_link::cobs_decode(first.frame.data(), first.frame.size() - 1,
                                      raw, sizeof(raw), raw_size));
    std::vector<uint8_t> malformed;
    for (const auto mutation : {std::pair<size_t, uint8_t>{4, 2}, {7, 1}}) {
        auto changed = std::vector<uint8_t>(raw, raw + raw_size);
        changed[mutation.first] = mutation.second;
        std::array<uint8_t, usb_link::kMaxEncodedFrame> encoded{};
        const size_t encoded_size = usb_link::cobs_encode(
            changed.data(), changed.size(), encoded.data(), encoded.size() - 1);
        ASSERT_GT(encoded_size, 0u);
        malformed.insert(malformed.end(), encoded.begin(), encoded.begin() + encoded_size);
        malformed.push_back(0);
    }
    std::vector<uint8_t> truncated(raw, raw + raw_size - 8);
    std::array<uint8_t, usb_link::kMaxEncodedFrame> truncated_frame{};
    const size_t truncated_size = usb_link::cobs_encode(
        truncated.data(), truncated.size(), truncated_frame.data(), truncated_frame.size() - 1);
    ASSERT_GT(truncated_size, 0u);
    malformed.insert(malformed.end(), truncated_frame.begin(),
                     truncated_frame.begin() + truncated_size);
    malformed.push_back(0);
    malformed.insert(malformed.end(), first.frame.begin(), first.frame.end());
    usb_link::Decoder recovery(&key);
    decoded.clear();
    recovery.feed(malformed.data(), malformed.size(), callback);
    ASSERT_EQ(decoded.size(), 1u);
    EXPECT_EQ(decoded.front().seq, first.record.seq);

    std::vector<uint8_t> oversized(usb_link::kMaxEncodedFrame, 0x7f);
    oversized.push_back(0);
    oversized.insert(oversized.end(), first.frame.begin(), first.frame.end());
    usb_link::Decoder overflow_decoder(&key);
    decoded.clear();
    overflow_decoder.feed(oversized.data(), oversized.size(), callback);
    ASSERT_EQ(decoded.size(), 1u);
    EXPECT_EQ(decoded.front().seq, first.record.seq);
}

TEST(UsbFraming, WrongEpochTamperReplayAndSequenceWrap) {
    const auto vectors = load_vectors();
    const auto& sample = find_vector(vectors, "python_to_cpp");
    const auto key = drive_link::HmacSha256(kFixtureSecret);

    usb_link::Decoder wrong_epoch(&key, sample.record.epoch + 1);
    std::vector<usb_link::Record> decoded;
    auto callback = [&](const usb_link::Record& record) { decoded.push_back(record); };
    wrong_epoch.feed(sample.frame.data(), sample.frame.size(), callback);
    EXPECT_TRUE(decoded.empty());

    usb_link::Decoder decoder(&key, sample.record.epoch);
    std::vector<uint8_t> tampered = sample.frame;
    tampered[tampered.size() - 3] ^= 0x40;
    decoder.feed(tampered.data(), tampered.size(), callback);
    EXPECT_TRUE(decoded.empty());
    decoder.feed(sample.frame.data(), sample.frame.size(), callback);
    ASSERT_EQ(decoded.size(), 1u);
    decoder.feed(sample.frame.data(), sample.frame.size(), callback);
    EXPECT_EQ(decoded.size(), 1u);

    const auto& bad_tag = find_vector(vectors, "negative_bad_tag");
    usb_link::Decoder negative_decoder(&key);
    decoded.clear();
    negative_decoder.feed(bad_tag.frame.data(), bad_tag.frame.size(), callback);
    EXPECT_TRUE(decoded.empty());

    usb_link::Record wrapped{};
    wrapped.channel = usb_link::Channel::Drive;
    wrapped.epoch = sample.record.epoch;
    wrapped.seq = 0;
    wrapped.length = 4;
    std::copy_n("wrap", 4, wrapped.payload);
    std::array<uint8_t, usb_link::kMaxEncodedFrame> encoded{};
    const size_t size = usb_link::encode_record(wrapped, key, encoded.data(), encoded.size());
    usb_link::Decoder wrap_decoder(&key, wrapped.epoch, 0xFFFFFFFFu);
    decoded.clear();
    wrap_decoder.feed(encoded.data(), size, callback);
    ASSERT_EQ(decoded.size(), 1u);
    EXPECT_EQ(decoded.front().seq, 0u);
}

TEST(UsbFraming, DiscoveryOnlyWithoutKeyAndDomainSeparatedKey) {
    const auto vectors = load_vectors();
    const auto& discovery = find_vector(vectors, "discovery_caps");
    const auto& signed_drive = find_vector(vectors, "drive_stop");
    char derived[65]{};
    ASSERT_TRUE(usb_link::derive_usb_key(kFixtureSecret, derived));
    EXPECT_STREQ(derived, "128f041b7e462bb15aaf3f16139d8f7dfbf805c1b7e9a9f440254ceada4bfece");
    EXPECT_FALSE(usb_link::derive_usb_key("short", derived));

    usb_link::Decoder decoder;
    std::vector<usb_link::Record> decoded;
    auto callback = [&](const usb_link::Record& record) { decoded.push_back(record); };
    decoder.feed(discovery.frame.data(), discovery.frame.size(), callback);
    ASSERT_EQ(decoded.size(), 1u);
    EXPECT_FALSE(decoded.front().authenticated);
    EXPECT_EQ(decoded.front().channel, usb_link::Channel::BootCaps);

    auto invalid_discovery = discovery.record;
    invalid_discovery.payload[8] ^= 1;
    std::array<uint8_t, usb_link::kMaxEncodedFrame> invalid_encoded{};
    EXPECT_EQ(usb_link::encode_discovery_record(
                  invalid_discovery, invalid_encoded.data(), invalid_encoded.size()), 0u);

    usb_link::Decoder no_key;
    decoded.clear();
    no_key.feed(signed_drive.frame.data(), signed_drive.frame.size(), callback);
    EXPECT_TRUE(decoded.empty());

    uint8_t raw[usb_link::kMaxRawRecord]{};
    size_t raw_size = 0;
    ASSERT_TRUE(usb_link::cobs_decode(discovery.frame.data(), discovery.frame.size() - 1,
                                      raw, sizeof(raw), raw_size));
    raw[5] = static_cast<uint8_t>(usb_link::Channel::Drive);
    std::array<uint8_t, usb_link::kMaxEncodedFrame> encoded{};
    const size_t encoded_size = usb_link::cobs_encode(
        raw, raw_size, encoded.data(), encoded.size() - 1);
    ASSERT_GT(encoded_size, 0u);
    encoded[encoded_size] = 0;
    decoded.clear();
    no_key.feed(encoded.data(), encoded_size + 1, callback);
    EXPECT_TRUE(decoded.empty());

    ASSERT_TRUE(usb_link::cobs_decode(discovery.frame.data(), discovery.frame.size() - 1,
                                      raw, sizeof(raw), raw_size));
    raw[usb_link::kHeaderSize + 8] ^= 1;
    const size_t invalid_caps_size = usb_link::cobs_encode(
        raw, raw_size, encoded.data(), encoded.size() - 1);
    ASSERT_GT(invalid_caps_size, 0u);
    encoded[invalid_caps_size] = 0;
    decoded.clear();
    no_key.feed(encoded.data(), invalid_caps_size + 1, callback);
    EXPECT_TRUE(decoded.empty());
}

TEST(UsbFraming, PayloadAndEncodedBounds) {
    const auto key = drive_link::HmacSha256(kFixtureSecret);
    usb_link::Record record{};
    record.channel = usb_link::Channel::Hardware;
    record.epoch = 1;
    record.seq = 1;
    std::array<uint8_t, usb_link::kMaxEncodedFrame> encoded{};

    record.length = 0;
    EXPECT_GT(usb_link::encode_record(record, key, encoded.data(), encoded.size()), 0u);
    record.length = usb_link::kMaxPayload;
    EXPECT_GT(usb_link::encode_record(record, key, encoded.data(), encoded.size()), 0u);
    record.length = usb_link::kMaxPayload + 1;
    EXPECT_EQ(usb_link::encode_record(record, key, encoded.data(), encoded.size()), 0u);

    record.length = usb_link::kMaxPayload;
    EXPECT_EQ(usb_link::encode_record(record, key, encoded.data(), 1), 0u);
}

}  // namespace
