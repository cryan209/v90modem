/* Offline fixture only. Impair the simulated analogue samples immediately
 * before the network ADC or after the network DAC. Never transcode the DS0,
 * delete media samples, or modify the production engine's RTP path. */
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <utility>

struct CourierLineBurst {
    enum Direction { Up, Down };
    bool enabled = false, up = false, down = false;
    int64_t begin = 0, end = 0;
    int peak = 0;
    uint32_t rng[2] = {0xa0b1c2d3U, 0x72394586U};
    uint64_t applied[2] = {}, changed[2] = {};

    // Format direction:after_ms:duration_ms:noise_peak.
    // A zero peak means silence; otherwise add deterministic uniform noise.
    bool parse(const char *spec) {
        if (!spec || !*spec) return true;
        const char *sep=std::strchr(spec, ':');
        if (!sep) return false;
        const auto direction_is=[&](const char *name) {
            return size_t(sep-spec)==std::strlen(name)
                && !std::strncmp(spec,name,size_t(sep-spec));
        };
        up = direction_is("up") || direction_is("both");
        down = direction_is("down") || direction_is("both");
        if (!up && !down) return false;
        const char *p=sep+1;
        const auto number=[&](int bound, char delimiter, int &value) {
            if (*p<'0' || *p>'9') return false;
            value=0;
            while (*p>='0' && *p<='9') {
                int digit=*p++-'0';
                if (value>(bound-digit)/10) return false;
                value=value*10+digit;
            }
            if (*p!=delimiter) return false;
            if (delimiter) ++p;
            return value<=bound;
        };
        int delay, duration, amplitude;
        if (!number(600000, ':', delay) || !number(60000, ':', duration)
            || duration == 0 || !number(32767, '\0', amplitude))
            return false;
        begin = int64_t(delay)*8;
        end = begin + int64_t(duration)*8;
        peak = amplitude;
        enabled = true;
        return true;
    }
    int16_t apply(int16_t sample, int64_t index, Direction dir) {
        if (!enabled || index < begin || index >= end
                || (dir == Up ? !up : !down))
            return sample;
        int value = 0;
        if (peak) {
            uint32_t x = rng[dir];
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            rng[dir] = x;
            value = std::clamp(int(sample) + int(x % unsigned(2*peak+1)) - peak,
                               -32768, 32767);
        }
        ++applied[dir];
        changed[dir] += value != sample;
        return int16_t(value);
    }
};

/* A chronological, non-overlapping schedule. Each event owns independent
 * sample counts and noise state; the legacy one-event syntax still works. */
struct CourierLineBursts {
    std::vector<CourierLineBurst> events;

    bool parse(const char *spec) {
        std::vector<CourierLineBurst> parsed;
        if (spec && *spec) {
            std::string schedule(spec);
            size_t start=0;
            for (;;) {
                size_t end=schedule.find(',',start);
                std::string token=schedule.substr(start,end==std::string::npos
                                                       ? end : end-start);
                CourierLineBurst burst;
                if (token.empty() || parsed.size()>=32 || !burst.parse(token.c_str())
                    || (!parsed.empty() && burst.begin<parsed.back().end))
                    return false;
                parsed.push_back(burst);
                if (end==std::string::npos) break;
                start=end+1;
            }
        }
        events=std::move(parsed);
        return true;
    }

    int16_t apply(int16_t sample, int64_t index, CourierLineBurst::Direction dir) {
        for (auto &event:events) {
            if (index<event.begin) break;
            if (index<event.end) return event.apply(sample,index,dir);
        }
        return sample;
    }
};
