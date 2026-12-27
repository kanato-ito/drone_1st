#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

/// 共有メモリを新しく作り、書ける状態で持つ。
/// 壊すときは自分の側の窓を閉じるだけで、名前は消さない（読み終えたターミナルが消す決まり）。
class SharedMemory {
public:
    /// 作れなければ std::system_error を投げる。
    SharedMemory(const std::string& name, std::size_t size);
    ~SharedMemory();
    SharedMemory(const SharedMemory&) = delete;
    SharedMemory& operator=(const SharedMemory&) = delete;

    std::span<std::uint8_t> bytes() { return {data_, size_}; }

    /// 名前を消す。もう無ければ何もしない。
    static void remove(const std::string& name);

private:
    std::uint8_t* data_ = nullptr;
    std::size_t size_ = 0;
};
