// Тест безблокировочного снимка на ПК:
//   g++ -std=c++11 -O2 -pthread -I src tools/host_snapshot_test.cpp -o /tmp/s && /tmp/s
// Ограничение: x86 сильнее упорядочивает память, чем Xtensa, поэтому тест проверяет ЛОГИКУ протокола
// (слоты + поколение), а не барьеры памяти ESP32.
#include <cstdio>
#include <atomic>
#include <thread>
#include <chrono>
#include "linear_encoder_snapshot.h"

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

// Все поля - функции одного счётчика i: любое смешение двух записей видно сразу.
static bool consistent(const LeSnapBox::Copy& c)
{
    const uint32_t i = (uint32_t)c.counts;
    return c.d_win == -(int32_t)i && c.dt_win == i * 3u && c.t_us == (i ^ 0xA5A5A5A5u);
}

int main()
{
    // 1) Начальное состояние и один publish
    {
        LeSnapBox b; b.init(0, 0, 0, 0);
        auto c = b.read();
        CHECK(c.counts == 0 && c.d_win == 0 && c.dt_win == 0 && c.t_us == 0, "init");
        b.publish(5, -5, 15, 5u ^ 0xA5A5A5A5u);
        c = b.read();
        CHECK(consistent(c) && c.counts == 5, "one publish");
    }

    // 2) Читатель вытеснил писателя посреди записи (то же ядро, прерывание выше приоритетом):
    //    писатель успел записать часть полей в неопубликованный слот. Читатель обязан вернуть прежнее
    //    целое состояние и не ждать.
    {
        LeSnapBox b; b.init(0, 0, 0, 0);
        b.publish(7, -7, 21, 7u ^ 0xA5A5A5A5u);
        const uint32_t w = (b.pub & 1u) ^ 1u;
        b.counts[w] = 8;  b.d_win[w] = -8;                 // запись оборвана: dt_win и t_us ещё старые
        auto c = b.read();
        CHECK(consistent(c) && c.counts == 7, "preempted writer: got counts=%d", c.counts);
    }

    // 3) Два потока: писатель публикует 3e7 раз, читатель непрерывно читает и проверяет целостность
    {
        LeSnapBox b; b.init(0, 0, 0, 0xA5A5A5A5u ^ 0u);
        b.publish(0, 0, 0, 0u ^ 0xA5A5A5A5u);
        std::atomic<bool> stop(false);
        const uint32_t N = 30000000u;
        std::thread wr([&]() {
            for (uint32_t i = 1; i <= N; i++) b.publish((int32_t)i, -(int32_t)i, i * 3u, i ^ 0xA5A5A5A5u);
            stop = true;
        });
        uint64_t reads = 0, bad = 0, torn_retry_fail = 0; uint32_t last = 0; bool monotone = true;
        while (!stop) {
            auto c = b.read(); reads++;
            if (!consistent(c)) bad++;
            if ((uint32_t)c.counts < last) monotone = false;
            last = (uint32_t)c.counts;
        }
        wr.join();
        auto c = b.read();
        printf("two threads: writes=%u reads=%llu torn=%llu monotone=%d final=%d\n",
               N, (unsigned long long)reads, (unsigned long long)bad, (int)monotone, c.counts);
        CHECK(bad == 0, "torn reads: %llu", (unsigned long long)bad);
        CHECK(monotone, "counts went backwards");
        CHECK(c.counts == (int32_t)N, "final value");
        (void)torn_retry_fail;
    }

    // 4) Переполнение поколения (биты 31..1) не ломает протокол
    {
        LeSnapBox b; b.init(0, 0, 0, 0xA5A5A5A5u);
        b.pub = 0xFFFFFFFEu;                                // поколение на максимуме, слот 0
        b.publish(1, -1, 3, 1u ^ 0xA5A5A5A5u);
        auto c = b.read();
        CHECK(consistent(c) && c.counts == 1, "generation wrap");
    }

    printf(fails ? "\nTESTS FAILED (%d)\n" : "\nALL TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
