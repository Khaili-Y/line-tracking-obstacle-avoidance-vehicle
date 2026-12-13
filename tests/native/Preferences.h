#pragma once
#include <stdint.h>
#include <stddef.h>
#include <map>
#include <string>
#include <cstring>

// Shared in-memory fixture for the Preferences API used by Gray8.
inline std::map<std::string, std::map<std::string, uint32_t>>& mockNvs() {
    static std::map<std::string, std::map<std::string, uint32_t>> values;
    return values;
}

inline unsigned& mockBlobWrites() {
    static unsigned count = 0;
    return count;
}
class Preferences {
public:
    bool begin(const char* name, bool readOnly = false) {
        name_ = name;
        read_only_ = readOnly;
        if (readOnly) return mockNvs().count(name_) != 0;
        mockNvs()[name_];
        return true;
    }
    void end() {}
    uint16_t getUShort(const char* key, uint16_t fallback = 0) { return get(key, fallback); }
    uint8_t getUChar(const char* key, uint8_t fallback = 0) { return get(key, fallback); }
    bool getBool(const char* key, bool fallback = false) { return get(key, fallback) != 0; }
    size_t putUShort(const char* key, uint16_t value) { return put(key, value, 2); }
    size_t putUChar(const char* key, uint8_t value) { return put(key, value, 1); }
    size_t putBool(const char* key, bool value) { return put(key, value, 1); }
    size_t getBytesLength(const char* key) {
        const auto it = blobs().find(name_ + "/" + key);
        return it == blobs().end() ? 0 : it->second.size();
    }
    size_t getBytes(const char* key, void* buffer, size_t size) {
        const size_t len = getBytesLength(key);
        if (!len || len > size) return 0;
        std::memcpy(buffer, blobs().at(name_ + "/" + key).data(), len);
        return len;
    }
    size_t putBytes(const char* key, const void* buffer, size_t size) {
        if (read_only_) return 0;
        ++mockBlobWrites();
        blobs()[name_ + "/" + key].assign(static_cast<const char*>(buffer), size);
        return size;
    }
private:
    static std::map<std::string, std::string>& blobs() {
        static std::map<std::string, std::string> data;
        return data;
    }
    uint32_t get(const char* key, uint32_t fallback) {
        const auto& values = mockNvs()[name_];
        const auto found = values.find(key);
        return found == values.end() ? fallback : found->second;
    }
    size_t put(const char* key, uint32_t value, size_t size) {
        if (read_only_) return 0;
        mockNvs()[name_][key] = value;
        return size;
    }
    std::string name_;
    bool read_only_ = false;
};
