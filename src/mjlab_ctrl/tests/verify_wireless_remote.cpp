// 公式ヘッダで Python 生成の wireless_remote (40 byte) を解釈できるか検証する。
//
// src/official_ctrl/wireless_remote.py が組み立てるバイト列を、実際に公式
// コントローラが使う unitree_sdk2 の UnitreeJoystick::extract() に食わせて
// 中身を JSON で吐く。これにより「バイトレイアウトの思い込み」を C++ 側の
// 定義で突き合わせできる（本統合の一番の前提なのでテストで固定する）。
//
// build:
//   g++ -std=c++17 -I/opt/unitree_robotics/include verify_wireless_remote.cpp \
//       -o /tmp/verify_wireless_remote
// run:
//   /tmp/verify_wireless_remote <40byte-binary-file>

#include <unitree/dds_wrapper/common/unitree_joystick.hpp>

#include <cstdio>
#include <cstring>

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <payload-file(40 bytes)>\n", argv[0]);
        return 2;
    }
    std::FILE* f = std::fopen(argv[1], "rb");
    if (!f) {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 2;
    }
    unitree::common::REMOTE_DATA_RX key;
    std::memset(&key, 0, sizeof(key));
    std::size_t n = std::fread(key.buff, 1, sizeof(key.buff), f);
    std::fclose(f);
    if (n != sizeof(key.buff)) {
        std::fprintf(stderr, "expected %zu bytes, got %zu\n", sizeof(key.buff), n);
        return 2;
    }

    // Axis は smooth=0.03 の一次遅れなので、収束させるため繰り返し extract する
    // （実機/シムでも lowstate 更新ごとに同じ処理が走る）。
    unitree::common::UnitreeJoystick js;
    for (int i = 0; i < 1000; ++i) {
        js.extract(key);
    }

    std::printf(
        "{\"sizeof_remote\":%zu,\"lx\":%.6f,\"ly\":%.6f,\"rx\":%.6f,\"ry\":%.6f,"
        "\"LT\":%.6f,\"RT\":%.6f,"
        "\"A\":%d,\"B\":%d,\"X\":%d,\"Y\":%d,"
        "\"up\":%d,\"down\":%d,\"left\":%d,\"right\":%d,"
        "\"LB\":%d,\"RB\":%d,\"start\":%d,\"back\":%d}\n",
        sizeof(unitree::common::REMOTE_DATA_RX),
        js.lx(), js.ly(), js.rx(), js.ry(), js.LT(), js.RT(),
        js.A(), js.B(), js.X(), js.Y(),
        js.up(), js.down(), js.left(), js.right(),
        js.LB(), js.RB(), js.start(), js.back());
    return 0;
}
