#!/usr/bin/env python3
"""Exercise the production LineReader with fragmented Arduino Stream input."""
from pathlib import Path
import subprocess
import tempfile

repo = Path(__file__).resolve().parents[1]
stream_header = r'''
#pragma once
#include <cstddef>

class Stream {
public:
    virtual int available() = 0;
    virtual int read() = 0;
};
'''

source = r'''
#include <cassert>
#include <cstring>
#include <string>
#include "Linereader.h"

class TestStream : public Stream {
public:
    void append(const std::string& bytes) { input += bytes; }
    int available() override { return static_cast<int>(input.size() - cursor); }
    int read() override { return available() ? static_cast<unsigned char>(input[cursor++]) : -1; }

private:
    std::string input;
    size_t cursor = 0;
};

int main()
{
    TestStream stream;
    LineReader<8> reader;
    using Result = LineReader<8>::Result;
    char line[8]{};
    const auto poll = [&]() { return reader.pollResult(stream, line, sizeof(line)); };

    // Bare CR completes immediately and does not consume the next command.
    stream.append("a\r");
    assert(poll() == Result::Line && std::strcmp(line, "a") == 0);
    stream.append("b\r");
    assert(poll() == Result::Line && std::strcmp(line, "b") == 0);

    // A split CRLF is one delimiter. An additional LF represents an empty line.
    stream.append("\n\nc\td\r\n");
    assert(poll() == Result::Line && line[0] == '\0');
    assert(poll() == Result::Line && std::strcmp(line, "c\td") == 0);
    assert(poll() == Result::Pending && stream.available() == 0);

    // The maximum-length line fits even when delivered in several writes.
    stream.append("1234");
    assert(poll() == Result::Pending);
    stream.append("567\n");
    assert(poll() == Result::Line && std::strcmp(line, "1234567") == 0);

    // Oversized input stays rejected across polls and discards its entire tail.
    stream.append("12345678");
    assert(poll() == Result::Pending);
    stream.append("save\r\nOK\n");
    assert(poll() == Result::Rejected && std::strcmp(line, "1234567") == 0);
    assert(poll() == Result::Line && std::strcmp(line, "OK") == 0);

    for (const char invalid : {'\0', '\b', '\x7f', static_cast<char>(0xff)}) {
        stream.append(std::string("x") + invalid + "save\nOK\n");
        assert(poll() == Result::Rejected);
        assert(poll() == Result::Line && std::strcmp(line, "OK") == 0);
    }

    // The legacy boolean API must never expose truncated commands.
    stream.append("save\n");
    assert(!reader.poll(stream, line, 4) && std::strcmp(line, "OK") == 0);
    stream.append("yes\n");
    assert(reader.poll(stream, line, 4) && std::strcmp(line, "yes") == 0);

    // A small budget bounds how much input is consumed on each pass.
    stream.append("abc\n");
    assert(reader.pollResult(stream, line, sizeof(line), 0) == Result::Pending);
    assert(stream.available() == 4);
    assert(reader.pollResult(stream, line, sizeof(line), 2) == Result::Pending);
    assert(stream.available() == 2);
    assert(reader.pollResult(stream, line, sizeof(line), 2) == Result::Line);
    assert(std::strcmp(line, "abc") == 0);

    // Each connection has independent framing, including across reconnects.
    TestStream usb;
    LineReader<8> usbReader;
    usb.append("us");
    stream.append("old");
    assert(usbReader.pollResult(usb, line, sizeof(line)) == Result::Pending);
    assert(poll() == Result::Pending);
    reader.reset();
    stream.append("new\r");
    assert(poll() == Result::Line && std::strcmp(line, "new") == 0);
    reader.reset();
    stream.append("\n");
    assert(poll() == Result::Line && line[0] == '\0');
    usb.append("b\n");
    assert(usbReader.poll(usb, line, sizeof(line)) && std::strcmp(line, "usb") == 0);

    stream.append("12345678");
    assert(poll() == Result::Pending);
    reader.reset();
    stream.append("ok\n");
    assert(poll() == Result::Line && std::strcmp(line, "ok") == 0);
}
'''

with tempfile.TemporaryDirectory(prefix="linereader-test-") as directory:
    work = Path(directory)
    (work / "Stream.h").write_text(stream_header)
    (work / "test.cpp").write_text(source)
    executable = work / "test"
    subprocess.run(
        ["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror",
         "-I", str(work), "-I", str(repo / "src"),
         str(work / "test.cpp"), "-o", str(executable)],
        check=True,
    )
    subprocess.run([str(executable)], check=True)
    print("LineReader framing, rejection, byte budget, and reset passed")
