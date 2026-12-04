// Betaflight CLI emulation: replays the ExpressLRS passthrough transcript.
//
// The checks mirror what the tools do with the replies:
//  - BFinitPassthrough.py: write '#', read_line(delims ['CCC', '# ']) and
//    require the stripped reply to end with '#'; 'get X' replies must contain
//    ' = <value>'; 'serial' lines parsed with
//    re.search('serial ((?:UART)?[0-9]+) ([0-9]+) ', line), mask & 64.
//  - web-flasher passthrough.js: same, with
//    /serial (?<port>(UART)?[0-9]+) (?<port_cfg>[0-9]+) /.
#include <string.h>
#include <unity.h>

#include <regex>
#include <string>

#include "usb/bf_cli.h"

using namespace htb;

struct FakeHost : CliHost {
    std::string out;
    bool armed = false;
    bool pt_started = false;
    uint32_t pt_baud = 0;
    bool log = false;
    int reboots = 0;
    void write(const char* s, size_t n) override { out.append(s, n); }
    bool passthroughBlockedByArm() override { return armed; }
    bool startPassthrough(uint32_t baud, char*, size_t) override {
        pt_started = true;
        pt_baud = baud;
        return true;
    }
    void printStatus() override { out += "STATUS\r\n"; }
    void printConfig() override { out += "{}\r\n"; }
    void setLog(bool on) override { log = on; }
    bool logEnabled() override { return log; }
    void reboot() override { reboots++; }
    const char* firmwareVersion() override { return "test"; }
};

void setUp() {}
void tearDown() {}

// Emulates SerialHelper.read_line: returns data up to and including the first
// delimiter, consuming it from the buffer; "" if no delimiter present.
static std::string readLine(std::string& buf, std::initializer_list<const char*> delims) {
    size_t best = std::string::npos, dl = 0;
    for (const char* d : delims) {
        size_t p = buf.find(d);
        if (p != std::string::npos && (best == std::string::npos || p < best)) {
            best = p;
            dl = strlen(d);
        }
    }
    if (best == std::string::npos) return "";
    std::string r = buf.substr(0, best + dl);
    buf.erase(0, best + dl);
    return r;
}

static std::string strip(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

static void test_elrs_python_transcript() {
    FakeHost h;
    UsbCli cli(h);

    // 1. Enter CLI with bare '#'.
    cli.feed("#");
    std::string start = readLine(h.out, {"CCC", "# "});
    TEST_ASSERT_TRUE(start.find("CCC") == std::string::npos);
    TEST_ASSERT_TRUE(strip(start).size() > 0);
    TEST_ASSERT_EQUAL_CHAR('#', strip(start).back());
    TEST_ASSERT_TRUE(cli.bfMode());

    // 2. Validation queries.
    struct Q {
        const char* cmd;
        const char* expect;
    } qs[] = {{"get serialrx_provider\r\n", " = CRSF"},
              {"get serialrx_inverted\r\n", " = OFF"},
              {"get serialrx_halfduplex\r\n", " = OFF"}};
    for (auto& q : qs) {
        cli.feed(q.cmd);
        std::string r = readLine(h.out, {"# "});
        TEST_ASSERT_TRUE_MESSAGE(strip(r).find(q.expect) != std::string::npos, q.cmd);
    }

    // 3. Port discovery.
    cli.feed("serial\r\n");
    std::regex py_re("serial ((?:UART)?[0-9]+) ([0-9]+) ");
    std::string port;
    for (;;) {
        std::string line = readLine(h.out, {"\n"});
        if (line.empty() || line.find('#') != std::string::npos) break;
        line = strip(line);
        std::smatch m;
        if (line.rfind("serial", 0) == 0 && std::regex_search(line, m, py_re)) {
            if ((std::stoi(m[2].str()) & 64) == 64) {
                port = m[1].str();
                break;
            }
        }
    }
    TEST_ASSERT_EQUAL_STRING("1", port.c_str());
    // JS regex on the same listing.
    {
        FakeHost h2;
        UsbCli c2(h2);
        c2.feed("#");
        c2.feed("serial\r\n");
        std::regex js_re("serial ((UART)?[0-9]+) ([0-9]+) ");
        std::string all = h2.out, found;
        std::string::const_iterator it = all.begin();
        std::smatch m;
        while (std::regex_search(it, all.cend(), m, js_re)) {
            if ((std::stoi(m[3].str()) & 64) == 64) {
                found = m[1].str();
                break;
            }
            it = m.suffix().first;
        }
        TEST_ASSERT_EQUAL_STRING("1", found.c_str());
    }

    // 4. Passthrough.
    h.out.clear();
    cli.feed(("serialpassthrough " + port + " 420000\r\n").c_str());
    TEST_ASSERT_TRUE(h.pt_started);
    TEST_ASSERT_EQUAL_UINT32(420000, h.pt_baud);
    TEST_ASSERT_TRUE(h.out.find("Forwarding") != std::string::npos);
    TEST_ASSERT_TRUE(cli.passthroughStarted());
    // After passthrough the CLI ignores further input (USB belongs to the pump).
    size_t before = h.out.size();
    cli.feed("help\r\n");
    TEST_ASSERT_EQUAL_UINT32(before, h.out.size());
}

static void test_web_flasher_style_crlf_and_reentry() {
    FakeHost h;
    UsbCli cli(h);
    cli.feed("#");
    readLine(h.out, {"# ", "CCC"});
    // '#' again while already in CLI (a previous run was aborted) re-prints the prompt.
    cli.feed("#");
    std::string r = readLine(h.out, {"# ", "CCC"});
    TEST_ASSERT_EQUAL_CHAR('#', strip(r).back());
    cli.feed("get serialrx_provider\r\n");
    r = readLine(h.out, {"# "});
    TEST_ASSERT_TRUE(strip(r).find(" = CRSF") != std::string::npos);
}

static void test_passthrough_refused_when_armed() {
    FakeHost h;
    h.armed = true;
    UsbCli cli(h);
    cli.feed("#");
    cli.feed("serialpassthrough 1 420000\r\n");
    TEST_ASSERT_FALSE(h.pt_started);
    TEST_ASSERT_TRUE(h.out.find("ARMED") != std::string::npos);
    TEST_ASSERT_TRUE(cli.bfMode());
    TEST_ASSERT_FALSE(cli.passthroughStarted());
}

static void test_bad_port_and_baud() {
    FakeHost h;
    UsbCli cli(h);
    cli.feed("#");
    cli.feed("serialpassthrough 3 420000\r\n");
    TEST_ASSERT_FALSE(h.pt_started);
    TEST_ASSERT_TRUE(h.out.find("INVALID PORT") != std::string::npos);
    cli.feed("serialpassthrough 1 abc\r\n");
    TEST_ASSERT_FALSE(h.pt_started);
    cli.feed("serialpassthrough 1\r\n");  // default baud
    TEST_ASSERT_TRUE(h.pt_started);
    TEST_ASSERT_EQUAL_UINT32(57600, h.pt_baud);
}

static void test_unknown_and_invalid_name() {
    FakeHost h;
    UsbCli cli(h);
    cli.feed("#");
    cli.feed("dump\r\n");
    TEST_ASSERT_TRUE(h.out.find("###ERROR IN input: UNKNOWN COMMAND, TRY 'HELP'###") != std::string::npos);
    cli.feed("get rx_spi_protocol\r\n");
    TEST_ASSERT_TRUE(h.out.find("INVALID NAME: rx_spi_protocol") != std::string::npos);
    cli.feed("exit\r\n");
    TEST_ASSERT_FALSE(cli.bfMode());
}

static void test_normal_cli_commands_and_silence() {
    FakeHost h;
    UsbCli cli(h);
    // Empty lines produce nothing (no unsolicited output).
    cli.feed("\r\n\r\n\n");
    TEST_ASSERT_EQUAL_UINT32(0, h.out.size());
    cli.feed("status\r\n");
    TEST_ASSERT_TRUE(h.out.find("STATUS") != std::string::npos);
    cli.feed("log on\r\n");
    TEST_ASSERT_TRUE(h.log);
    cli.feed("log off\n");
    TEST_ASSERT_FALSE(h.log);
    cli.feed("reboot\r");
    TEST_ASSERT_EQUAL(1, h.reboots);
    cli.feed("bogus\r\n");
    TEST_ASSERT_TRUE(h.out.find("Unknown command") != std::string::npos);
    // '#' in the middle of a line does not enter BF mode.
    cli.feed("he#lp\r\n");
    TEST_ASSERT_FALSE(cli.bfMode());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_elrs_python_transcript);
    RUN_TEST(test_web_flasher_style_crlf_and_reentry);
    RUN_TEST(test_passthrough_refused_when_armed);
    RUN_TEST(test_bad_port_and_baud);
    RUN_TEST(test_unknown_and_invalid_name);
    RUN_TEST(test_normal_cli_commands_and_silence);
    return UNITY_END();
}
