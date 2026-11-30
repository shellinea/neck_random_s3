#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

class Channel {
public:
    bool send(int value) {
        { std::lock_guard<std::mutex> lock(mutex_); if (closed_) return false; queue_.push(value); }
        ready_.notify_one();
        return true;
    }
    bool receive(int& value) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [&] { return closed_ || !queue_.empty(); });
        if (queue_.empty()) return false;
        value = queue_.front(); queue_.pop();
        return true;
    }
    void close() {
        { std::lock_guard<std::mutex> lock(mutex_); closed_ = true; }
        ready_.notify_all();
    }
private:
    std::mutex mutex_;
    std::condition_variable ready_;
    std::queue<int> queue_;
    bool closed_ = false;
};

int main() {
    Channel c;
    std::vector<int> observed;
    std::thread reader([&] { int value; while (c.receive(value)) observed.push_back(value); });
    std::thread writer([&] { for (int i = 1; i <= 1000; ++i) c.send(i); c.close(); });
    writer.join(); reader.join();
    if (c.send(1001) || observed.size() != 1000) return 1;
    for (std::size_t i = 0; i < observed.size(); ++i) if (observed[i] != static_cast<int>(i + 1)) return 2;
    Channel empty;
    bool got = false;
    std::thread waiting([&] { int value; got = empty.receive(value); });
    empty.close(); waiting.join();
    if (got) return 3;
    std::puts("06 std::thread: 1000 ordered, drained and joined; close wakes an empty receiver PASS");
}
