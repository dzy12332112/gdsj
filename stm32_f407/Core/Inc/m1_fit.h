#pragma once
// 编码器固定后，配对使用 400 和 600 毫秒的测试数据。
// M1 正、反转各一列。M1_TRACK_GAIN 为每落后 1 转/分增加的占空比，M1_TRACK_CAP 为附加占空比上限。
#define M1_TRACK_GAIN {0.000250796f, 0.000251517f}
#define M1_TRACK_CAP {0.004359184f, 0.000612603f}
