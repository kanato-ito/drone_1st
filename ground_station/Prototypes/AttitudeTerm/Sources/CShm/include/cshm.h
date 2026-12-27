#ifndef CSHM_H
#define CSHM_H

#include <stddef.h>

/// 共有メモリを新しく作って data を写す。成功なら 0、失敗なら errno。
/// 読み終わったあとに消すのは、受け取ったターミナルの仕事（kitty の方式の決まり）。
int cshm_write(const char *name, const void *data, size_t length);

/// ターミナルが消さなかったときの後始末。無ければ何もしない。
void cshm_unlink(const char *name);

#endif
