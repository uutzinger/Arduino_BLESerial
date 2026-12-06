// Non-blocking reader for ASCII command lines from an Arduino Stream.
#ifndef LINEREADER_H
#define LINEREADER_H

#include <Stream.h>
#include <string.h>

template <size_t N>
class LineReader {
    static_assert(N > 0, "LineReader needs room for a NUL terminator");

public:
    enum class Result { Pending, Line, Rejected };

    // Legacy interface. Only complete, valid lines are passed to callers.
    bool poll(Stream& stream, char* out, size_t outLen) {
        return pollResult(stream, out, outLen) == Result::Line;
    }

    // Consume at most maxBytes bytes and return at most one line or rejection.
    // A CR ends a line immediately. A single following LF is consumed with it,
    // even when it arrives in a later poll. Empty lines are valid.
    // Only Line writes to out, with a NUL terminator. Rejected input is consumed
    // through its delimiter, so neither its prefix nor its suffix is returned.
    Result pollResult(Stream& stream, char* out, size_t outLen, size_t maxBytes = N) {
        for (size_t count = 0; count < maxBytes && stream.available() > 0; ++count) {
            const int byte = stream.read();
            if (byte < 0) break;

            if (skipLF_) {
                skipLF_ = false;
                if (byte == '\n') continue;
            }

            if (byte == '\r' || byte == '\n') {
                skipLF_ = byte == '\r';
                const size_t length = length_;
                const bool rejected = discarding_ || !out || length >= outLen;
                length_ = 0;
                discarding_ = false;
                if (rejected) return Result::Rejected;

                memcpy(out, buffer_, length);
                out[length] = '\0';
                return Result::Line;
            }

            if (!discarding_) {
                if (length_ == N - 1 || (byte != '\t' && (byte < ' ' || byte > '~'))) {
                    discarding_ = true;
                } else {
                    buffer_[length_++] = static_cast<char>(byte);
                }
            }
        }
        return Result::Pending;
    }

    // Drop a partial command and delimiter state when the stream's peer changes.
    void reset() {
        length_ = 0;
        discarding_ = false;
        skipLF_ = false;
    }

private:
    char buffer_[N]{};
    size_t length_ = 0;
    bool discarding_ = false;
    bool skipLF_ = false;
};

#endif // LINEREADER_H
