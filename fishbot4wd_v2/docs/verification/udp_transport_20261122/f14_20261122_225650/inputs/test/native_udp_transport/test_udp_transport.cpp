#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <algorithm>
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
struct micro_ros_agent_locator { int address = 1; uint16_t port = 8888; } locator;
struct uxrCustomTransport { void *args = &locator; } transport;
static int64_t now_ms = 0;
static int64_t uxr_millis() { return now_ms; }
static void delay(int duration) { now_ms += duration; }
static struct FakeUDP {
    int ready = 0, received = 0;
    bool begin_ok = true, end_ok = true;
    size_t written = 4;
    unsigned reads = 0, writes = 0, flushes = 0;
    int parsePacket() { return ready; }
    int available() { return ready; }
    int read(uint8_t *buffer, size_t len) {
        ++reads;
        if (received > 0) std::memset(buffer, 0x42, std::min(len, static_cast<size_t>(received)));
        return received;
    }
    int beginPacket(int, uint16_t) { return begin_ok; }
    size_t write(const uint8_t *, size_t) { ++writes; return written; }
    int endPacket() { return end_ok; }
    void flush() { ++flushes; }
} udp_client;
#include "callbacks.inc"
static void reset() { udp_client = FakeUDP(); now_ms = 0; }
static void timeout_error_code() {
    uint8_t buffer[8] = {}, error = 0xa5;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, sizeof(buffer), 3, &error) == 0);
    CHECK(error == 0 && now_ms == 3 && udp_client.reads == 0);
}
static void read_success() {
    udp_client.ready = 4; udp_client.received = 4;
    uint8_t buffer[5] = {}, error = 0xa5; buffer[4] = 0x7f;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, 4, 3, &error) == 4);
    CHECK(error == 0 && buffer[0] == 0x42 && buffer[4] == 0x7f);
}
static void read_negative() {
    udp_client.ready = 4; udp_client.received = -1;
    uint8_t buffer[4] = {}, error = 0;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, 4, 3, &error) == 0 && error != 0);
}
static void read_oversize_result() {
    udp_client.ready = 4; udp_client.received = 9;
    uint8_t buffer[4] = {}, error = 0;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, 4, 3, &error) == 0 && error != 0);
}
static void read_zero_failure() {
    udp_client.ready = 4; udp_client.received = 0;
    uint8_t buffer[4] = {}, error = 0;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, 4, 3, &error) == 0 && error != 0);
}
static void write_success() {
    uint8_t buffer[4] = {}, error = 0xa5;
    CHECK(platformio_transport_write_wifi_udp(&transport, buffer, 4, &error) == 4 && error == 0);
}
static void write_failure() {
    uint8_t buffer[4] = {};
    for (int variant = 0; variant < 3; ++variant) {
        reset(); uint8_t error = 0;
        if (variant == 0) udp_client.begin_ok = false;
        if (variant == 1) udp_client.written = 2;
        if (variant == 2) udp_client.end_ok = false;
        CHECK(platformio_transport_write_wifi_udp(&transport, buffer, 4, &error) == 0 && error != 0);
    }
}
static void invalid_arguments() {
    uint8_t buffer[4] = {}, error = 0;
    CHECK(platformio_transport_write_wifi_udp(nullptr, buffer, 4, &error) == 0 && error != 0);
    error = 0;
    CHECK(platformio_transport_write_wifi_udp(&transport, nullptr, 4, &error) == 0 && error != 0);
    error = 0;
    CHECK(platformio_transport_read_wifi_udp(&transport, nullptr, 4, 1, &error) == 0 && error != 0);
    CHECK(udp_client.reads == 0 && udp_client.writes == 0);
}
static void optional_error_pointer() {
    uint8_t buffer[4] = {};
    CHECK(platformio_transport_write_wifi_udp(&transport, buffer, 4, nullptr) == 4);
    udp_client.ready = 4; udp_client.received = -1;
    CHECK(platformio_transport_read_wifi_udp(&transport, buffer, 4, 1, nullptr) == 0);
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"timeout_error_code", timeout_error_code}, {"read_success", read_success}, {"read_negative", read_negative},
        {"read_oversize_result", read_oversize_result}, {"read_zero_failure", read_zero_failure},
        {"write_success", write_success}, {"write_failure", write_failure}, {"invalid_arguments", invalid_arguments},
        {"optional_error_pointer", optional_error_pointer},
    };
    unsigned ran = 0, failed = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; reset();
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
