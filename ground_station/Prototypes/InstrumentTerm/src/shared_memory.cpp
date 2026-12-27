#include "shared_memory.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <system_error>

SharedMemory::SharedMemory(const std::string& name, std::size_t size) : size_(size) {
    const int fd = shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), "共有メモリを作れない");
    }
    void* p = MAP_FAILED;
    if (ftruncate(fd, static_cast<off_t>(size)) == 0) {
        p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    }
    const int error = errno;
    close(fd);  // 閉じても、開いた窓（mmap）は使える
    if (p == MAP_FAILED) {
        remove(name);
        throw std::system_error(error, std::generic_category(), "共有メモリを使えない");
    }
    data_ = static_cast<std::uint8_t*>(p);
}

SharedMemory::~SharedMemory() { munmap(data_, size_); }

void SharedMemory::remove(const std::string& name) { shm_unlink(name.c_str()); }
