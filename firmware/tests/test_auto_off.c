/* Test auto_off.h: khi nào gửi lệnh tắt "driver tự gửi vị trí". */
#include "test_common.h"
#include "auto_off.h"

int main(void)
{
    for (int k = 0; k < 2; k++) {                          /* k = 1: bộ đếm ms quay vòng giữa bài thử */
        uint32_t t = k ? 0xFFFFFF00u : 1500u; AutoOff a = { 0 };
        CHECK(auto_off_should_send(&a, t, true, true, false, 1000));                 /* khởi động: một lần cho driver online */
        for (uint32_t i = 1; i < 5000; i += 7) CHECK(!auto_off_should_send(&a, t + i, false, true, false, 1000));   /* driver im: không gửi nữa */
        t += 5000; unsigned n = 0; uint32_t last = 0;
        for (uint32_t i = 0; i < 10000; i += 8)            /* driver vẫn tự gửi: nhắc lại, mỗi giây một lần */
            if (auto_off_should_send(&a, t + i, false, true, true, 1000)) { if (n) CHECK(i - last >= 1000 && i - last < 1010); else CHECK_EQ(i, 0); last = i; n++; }
        CHECK_EQ(n, 10);
        AutoOff b = { 0 };                                 /* driver chưa có điện lúc MCU khởi động */
        CHECK(!auto_off_should_send(&b, t, true, false, false, 1000));
        CHECK(!auto_off_should_send(&b, t + 3000, false, true, false, 1000));        /* lên sau, im lặng: không cần gửi */
        CHECK(auto_off_should_send(&b, t + 3008, false, true, true, 1000));          /* lên sau mà tự gửi: tắt ngay */
        CHECK(!auto_off_should_send(&b, t + 3016, false, false, true, 1000));
    }
    return test_done("test_auto_off");
}
