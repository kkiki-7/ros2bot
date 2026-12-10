#include <cstdint>
#include <cstring>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include "status.inc"
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
class FishBotConfig {
public:
    int8_t split_str(const char *line, char result[][32]);
    int8_t loop_config_uart(int c, char result[][32]);
} config;
#include "parser.inc"
struct Result {
    uint64_t before = 0x1122334455667788ULL;
    char fields[2][32] = {};
    uint64_t after = 0x8877665544332211ULL;
    void intact() { CHECK(before == 0x1122334455667788ULL && after == 0x8877665544332211ULL); }
    void clear() { CHECK(fields[0][0] == '\0' && fields[1][0] == '\0'); }
};
static int feed(const std::string &line, Result &result) {
    int status = CONFIG_PARSE_NODATA;
    for (unsigned char c : line) status = config.loop_config_uart(c, result.fields);
    result.intact(); return status;
}
static void valid() {
    Result r; CHECK(config.split_str("$pid_kp=0.80", r.fields) == CONFIG_PARSE_OK);
    CHECK(std::string(r.fields[0]) == "pid_kp" && std::string(r.fields[1]) == "0.80"); r.intact();
}
static void empty_key() {
    Result r; CHECK(config.split_str("$=value", r.fields) == CONFIG_PARSE_ERROR); r.clear(); r.intact();
}
static void field_bounds() {
    for (int side = 0; side < 2; ++side)
        for (unsigned length : {31u, 32u, 600u}) {
            Result r;
            const std::string text = "$" + (side == 0 ? std::string(length, 'k') : "k") + "=" +
                (side == 1 ? std::string(length, 'v') : "v");
            CHECK(config.split_str(text.c_str(), r.fields) == (length == 31 ? CONFIG_PARSE_OK : CONFIG_PARSE_ERROR));
            if (length != 31) r.clear();
            r.intact();
        }
}
static void delimiters() {
    for (const char *text : {"plain", "$key", "$a=b=c", "$$=v=v", ""}) {
        Result r; CHECK(config.split_str(text, r.fields) == CONFIG_PARSE_ERROR); r.clear(); r.intact();
    }
    Result r; CHECK(config.split_str("$key=", r.fields) == CONFIG_PARSE_OK); // Syntax only; writer rejects empty values.
}
static void overflow_recovery() {
    Result r;
    CHECK(feed("$k=" + std::string(1024, 'x') + "$command=restart\n", r) == CONFIG_PARSE_ERROR); r.clear();
    CHECK(feed("$pid_kp=0.80\n", r) == CONFIG_PARSE_OK);
    CHECK(std::string(r.fields[0]) == "pid_kp" && std::string(r.fields[1]) == "0.80");
}
static void invalid_byte() {
    for (unsigned char bad : {0u, 1u, 9u, 127u, 255u}) {
        Result r;
        const std::string line = std::string("$command=re") + static_cast<char>(bad) + "start\n";
        CHECK(feed(line, r) == CONFIG_PARSE_ERROR); r.clear();
        CHECK(feed("$k=v\n", r) == CONFIG_PARSE_OK);
    }
}
static void crlf() {
    Result r; CHECK(feed("$pid_ki=0.05\r\n", r) == CONFIG_PARSE_OK);
    CHECK(std::string(r.fields[1]) == "0.05");
    CHECK(feed("$command=re\rstart\n", r) == CONFIG_PARSE_ERROR); r.clear();
}
static void partial() {
    Result r;
    for (unsigned char c : std::string("$k=value")) CHECK(config.loop_config_uart(c, r.fields) == CONFIG_PARSE_NODATA);
    CHECK(config.loop_config_uart(-1, r.fields) == CONFIG_PARSE_NODATA);
    CHECK(config.loop_config_uart('\n', r.fields) == CONFIG_PARSE_OK);
    CHECK(std::string(r.fields[1]) == "value"); r.intact();
}
static void null_inputs() {
    Result r; CHECK(config.split_str(nullptr, r.fields) == CONFIG_PARSE_ERROR); r.clear();
    CHECK(config.split_str("$k=v", nullptr) == CONFIG_PARSE_ERROR);
    CHECK(config.loop_config_uart('x', nullptr) == CONFIG_PARSE_ERROR);
}
static void fuzz_safety() {
    std::mt19937 rng(20261122);
    for (int trial = 0; trial < 2000; ++trial) {
        std::string line;
        const size_t size = rng() % 1200;
        for (size_t i = 0; i < size; ++i) line += static_cast<char>(rng() % 256);
        Result r; const int result = config.split_str(line.c_str(), r.fields); r.intact();
        if (result == CONFIG_PARSE_OK) {
            CHECK(std::strlen(r.fields[0]) > 0 && std::strlen(r.fields[0]) < 32 && std::strlen(r.fields[1]) < 32);
        } else { CHECK(result == CONFIG_PARSE_ERROR); r.clear(); }
        feed(line + "\n", r); r.intact();
    }
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"valid", valid}, {"empty_key", empty_key}, {"field_bounds", field_bounds},
        {"delimiters", delimiters}, {"overflow_recovery", overflow_recovery}, {"invalid_byte", invalid_byte},
        {"crlf", crlf}, {"partial", partial}, {"null_inputs", null_inputs}, {"fuzz_safety", fuzz_safety}};
    unsigned ran = 0, failed = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; Result reset; config.loop_config_uart('\n', reset.fields);
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
