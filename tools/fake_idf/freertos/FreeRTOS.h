#pragma once
/* Однопоточный тест: считаем только вложенность критических секций. */
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
extern int fake_lock_depth;
#define portENTER_CRITICAL(m) ((void)(m), fake_lock_depth++)
#define portEXIT_CRITICAL(m)  ((void)(m), fake_lock_depth--)
