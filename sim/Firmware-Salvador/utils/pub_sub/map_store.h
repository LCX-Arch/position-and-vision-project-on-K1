#pragma once

#include <map>
#include <mutex>
#include <optional>

namespace htwk {
// Thread-safe MapStore for key-value pairs
template <typename Key, typename Value>
class MapStore {
public:
    MapStore() = default;

    void put(const Key& key, const Value& value) {
        std::unique_lock<std::mutex> lock(mtx);
        data[key] = value;
    }

    std::optional<Value> get(const Key& key) {
        std::unique_lock<std::mutex> lock(mtx);
        auto it = data.find(key);
        if (it != data.end()) {
            return it->second;
        }
        return std::nullopt;
    }

    std::optional<Value> get_nearest(const Key& key) {
        std::unique_lock<std::mutex> lock(mtx);
        if (data.empty()) {
            return std::nullopt;
        }
        auto it = data.lower_bound(key);
        if (it == data.begin()) {
            return it->second;
        }
        if (it == data.end()) {
            return std::prev(it)->second;
        }
        auto prev_it = std::prev(it);
        if ((key - prev_it->first) <= (it->first - key)) {
            return prev_it->second;
        }
        return it->second;
    }

    std::optional<Value> nearest(const Key& key) {
        return get_nearest(key);
    }

    bool contains(const Key& key) {
        std::unique_lock<std::mutex> lock(mtx);
        return data.find(key) != data.end();
    }

    size_t size() {
        std::unique_lock<std::mutex> lock(mtx);
        return data.size();
    }

    std::map<Key, Value> get_all() {
        std::unique_lock<std::mutex> lock(mtx);
        return data;
    }

    void clear_last_n(size_t n) {
        std::unique_lock<std::mutex> lock(mtx);
        if (data.size() > n) {
            auto it = data.begin();
            std::advance(it, n);
            data.erase(data.begin(), it);
        }
    }

    void clear_before(const Key& key) {
        std::unique_lock<std::mutex> lock(mtx);
        data.erase(data.begin(), data.find(key));
    }

private:
    std::map<Key, Value> data;
    std::mutex mtx;
};
}  // namespace htwk