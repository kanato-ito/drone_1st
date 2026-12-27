#include "cshm.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

int cshm_write(const char *name, const void *data, size_t length) {
    int fd = shm_open(name, O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0) {
        return errno;
    }
    int result = 0;
    if (ftruncate(fd, (off_t)length) != 0) {
        result = errno;
    } else {
        void *p = mmap(NULL, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (p == MAP_FAILED) {
            result = errno;
        } else {
            memcpy(p, data, length);
            munmap(p, length);
        }
    }
    close(fd);
    if (result != 0) {
        shm_unlink(name);
    }
    return result;
}

void cshm_unlink(const char *name) {
    shm_unlink(name);
}
