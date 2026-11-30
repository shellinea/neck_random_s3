#include "geometry.hpp"
#include <cstdio>

int main() {
    using namespace neck;
    struct Case { Pose input, expected; };
    const Case cases[] = {{{1700,1800},{1660,1800}}, {{1700,1850},{1580,1850}},
                          {{1700,1880},{1555,1880}}, {{1300,2000},{1445,1960}}};
    for (const auto& test : cases) {
        const auto got = constrain(test.input);
        std::printf("01 %d,%d => %d,%d\n", test.input.yaw, test.input.pitch, got.yaw, got.pitch);
        if (!(got == test.expected) || !(constrain(got) == got)) return 1;
    }
}
