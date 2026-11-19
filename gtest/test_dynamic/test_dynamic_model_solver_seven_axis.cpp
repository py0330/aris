#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include <aris/core/core.hpp>
#include <aris/dynamic/dynamic.hpp>
#include <aris/dynamic/mechanism_seven_axis5.hpp>

namespace {

// 构建一个带基座偏移与连杆偏移的七轴模型（转轴序列 z-x-z-x-z-x-y） //
auto createSevenAxis5Model() -> std::unique_ptr<aris::dynamic::Model> {
    aris::dynamic::SevenAxisParam5 param;
    param.d1 = 0.2;   // 法兰盘（基座）到基础坐标系的距离
    param.d3 = 0.3;   // 第一段连杆偏移
    param.d5 = 0.4;   // 第二段连杆偏移
    param.d7 = 0.1;   // 第三段连杆偏移
    param.tool0_pe[2] = 0.05;
    param.install_method = 0;
    return aris::dynamic::createModelSevenAxis5(param);
}

// 反解全根往返：正解得到末端位姿后，对全部 8 个根做反解，再正解应还原末端 //
TEST(ModelSolverSevenAxis5, PositionRoundTrip) {
    auto m = createSevenAxis5Model();

    const auto out_pos_size = static_cast<int>(m->outputPosSize());
    const auto root_num = m->inverseRootNumber();
ASSERT_EQ(out_pos_size, 7);   // pe321(6) + 独立轴 q5(1)
	ASSERT_EQ(root_num, 8);       // q6 四次方程 4 槽位 × 313 双解

    const double phy_samples[][7]{
        { 0.1, -0.2,  0.3, -0.4,  0.5, -0.6,  0.7},
        {-0.2,  0.15,-0.1,  0.25,-0.35, 0.45, 0.1},
        { 0.3,  0.2, -0.15,-0.1,  0.05, 0.0, -0.3},
    };

    std::vector<int> root_covered(static_cast<size_t>(root_num), 0);

    for (const auto &q : phy_samples) {
        double out_pos[7];
        ASSERT_TRUE(m->forwardKinematics(q, out_pos, nullptr, q) == 0);

        for (std::int64_t root = 0; root < root_num; ++root) {
            SCOPED_TRACE(::testing::Message() << "root=" << root);

            double q_back[7]{0, 0, 0, 0, 0, 0, 0};
            double out_recheck[7];
            if (m->inverseKinematics(out_pos, q_back, &root, q) != 0) {
                continue;
            }

            root_covered[static_cast<size_t>(root)] = 1;
            EXPECT_TRUE(m->forwardKinematics(q_back, out_recheck, nullptr, q_back) == 0);
            EXPECT_TRUE(aris::dynamic::s_is_equal(7, 1, out_pos, out_recheck, 1e-8));
        }
    }

// q5 独立轴下，q6 的四次方程并非恒有 4 个实根，因此并非每个 root 都有效；
	// 只需保证至少有一个 root 能反解（有效 root 的往返已在循环内校验）。
	int covered_count = 0;
	for (auto c : root_covered) covered_count += c;
	EXPECT_GE(covered_count, 1);
}

// getWhichInverseRoot 应能从 8 个根中选回原始关节角对应的根 //
TEST(ModelSolverSevenAxis5, GetWhichInverseRoot) {
    auto m = createSevenAxis5Model();

    const double q[7]{0.2, -0.3, 0.1, -0.5, 0.4, 0.6, -0.2};
    double out_pos[7];
    ASSERT_TRUE(m->forwardKinematics(q, out_pos, nullptr, q) == 0);

    std::int64_t root{-1};
    ASSERT_TRUE(m->getWhichInverseRoot(out_pos, q, &root) == 0);
    EXPECT_GE(root, 0);
    EXPECT_LT(root, m->inverseRootNumber());

    double q_back[7];
    ASSERT_TRUE(m->inverseKinematics(out_pos, q_back, &root, q) == 0);
    double out_recheck[7];
    ASSERT_TRUE(m->forwardKinematics(q_back, out_recheck, nullptr, q_back) == 0);
    EXPECT_TRUE(aris::dynamic::s_is_equal(7, 1, out_pos, out_recheck, 1e-8));
}

// 不可达的末端位姿应返回非 0 //
TEST(ModelSolverSevenAxis5, UnreachableTarget) {
    auto m = createSevenAxis5Model();

    const double q[7]{0, 0, 0, 0, 0, 0, 0};
    double out_pos[7];
    ASSERT_TRUE(m->forwardKinematics(q, out_pos, nullptr, q) == 0);

    out_pos[0] = 100.0;  // 远超出工作空间

    double q_back[7];
    EXPECT_TRUE(m->inverseKinematics(out_pos, q_back, nullptr, q) != 0);
}

// 模型从 XML 反序列化（真机加载 seven5.xml 的路径）后，反解仍应可用 //
// 回归：solver 曾只在 createModelSevenAxis5 里缓存 DH 参数，
//       从 XML 加载时 Imp 里缓存为空，导致反解必然失败。
TEST(ModelSolverSevenAxis5, XmlRoundTripInverseKinematics) {
    auto m = createSevenAxis5Model();

    aris::dynamic::Model m2;
    aris::core::fromXmlString(m2, aris::core::toXmlString(*m));
    m2.init();

    const double q[7]{0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7};
    double out_pos[7];
    ASSERT_TRUE(m2.forwardKinematics(q, out_pos, nullptr, q) == 0);

    double q_back[7]{0, 0, 0, 0, 0, 0, 0};
    ASSERT_TRUE(m2.inverseKinematics(out_pos, q_back, nullptr, q) == 0);

    double out_recheck[7];
    ASSERT_TRUE(m2.forwardKinematics(q_back, out_recheck, nullptr, q_back) == 0);
    EXPECT_TRUE(aris::dynamic::s_is_equal(7, 1, out_pos, out_recheck, 1e-8));
}

// 复现测试人员反馈的失败场景：seven5.xml 的 DH 参数 + main.cpp 里的给定关节角，
// 模型从 XML 加载后反解不能失败。
TEST(ModelSolverSevenAxis5, Seven5XmlTesterScenario) {
    aris::dynamic::SevenAxisParam5 param;
    param.d1 = 0.1609;
    param.d3 = 0.348;
    param.d5 = 0.28675;
    param.d7 = 0.075;
    param.tool0_pe[2] = 0.05209;
    param.install_method = 0;
    auto m = aris::dynamic::createModelSevenAxis5(param);

    aris::dynamic::Model m2;
    aris::core::fromXmlString(m2, aris::core::toXmlString(*m));
    m2.init();

    // 与 main.cpp 相同的关节角（度） //
    double q[7]{15.1, -15.514, -31.523, 57.793, 15.667, 87.833, 4.523};
    aris::dynamic::s_nv(7, aris::PI / 180.0, q);  // 度 -> 弧度

    double out_pos[7];
    ASSERT_TRUE(m2.forwardKinematics(q, out_pos, nullptr, q) == 0);

    double q_back[7]{0, 0, 0, 0, 0, 0, 0};
    ASSERT_TRUE(m2.inverseKinematics(out_pos, q_back, nullptr, q) == 0);

    double out_recheck[7];
    ASSERT_TRUE(m2.forwardKinematics(q_back, out_recheck, nullptr, q_back) == 0);
    EXPECT_TRUE(aris::dynamic::s_is_equal(7, 1, out_pos, out_recheck, 1e-8));
}

// isSingular：零位/肘部/肩部奇异应报 true，一般位形应报 false //
TEST(ModelSolverSevenAxis5, SingularityDetection) {
    auto m = createSevenAxis5Model();

    auto is_singular = [&](const std::array<double, 7> &q) -> bool {
        m->setInputPos(q.data());
        EXPECT_TRUE(m->forwardKinematics() == 0);
        return m->isSingular();  // 默认阈值 1e-7
    };

    // 零位：肘部(q4=0) + 腕部(q5=0) 同时奇异
    EXPECT_TRUE(is_singular({ 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0}));
    // 肘部奇异：q4 = 0（轴 3/5 平行）
    EXPECT_TRUE(is_singular({ 0.1, -0.2,  0.3,  0.0,  0.5, -0.6,  0.7}));
    // 肩部奇异：q2 = 0（轴 1/3 平行）
    EXPECT_TRUE(is_singular({ 0.1,  0.0,  0.3, -0.4,  0.5, -0.6,  0.7}));
    // 一般位形：不奇异
    EXPECT_FALSE(is_singular({ 0.1, -0.2,  0.3, -0.4,  0.5, -0.6,  0.7}));

// 测试人员反馈的 seven5.xml 位形：不奇异。
	// 独立轴由 q6 改为 q5 后，雅可比随之改变，0.05 阈值下也不再误报。
	aris::dynamic::SevenAxisParam5 param;
	param.d1 = 0.1609; param.d3 = 0.348; param.d5 = 0.28675; param.d7 = 0.075;
	param.tool0_pe[2] = 0.05209;
	auto m2 = aris::dynamic::createModelSevenAxis5(param);

	double q[7]{15.1, -15.514, -31.523, 57.793, 15.667, 87.833, 4.523};
	aris::dynamic::s_nv(7, aris::PI / 180.0, q);
	m2->setInputPos(q);
	EXPECT_TRUE(m2->forwardKinematics() == 0);
	EXPECT_FALSE(m2->isSingular());          // 默认阈值：不奇异
	EXPECT_FALSE(m2->isSingular(0.05));      // 0.05 阈值：q5 独立轴下不再误报
}

}  // namespace
