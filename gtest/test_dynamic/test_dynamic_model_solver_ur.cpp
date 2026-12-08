#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include <aris/dynamic/dynamic.hpp>
#include <aris/dynamic/mechanism_ur.hpp>

namespace {

struct UrTestConfig {
    std::string name;
    double factor{1.0};
    double offset{0.0};
    int install_method{0};
    bool if_compute_vel_by_diff{false};
    std::vector<double> tool0_pe;
    std::vector<double> base2ref_pe;

    // Physical input trajectory (converted to command space via factor/offset).
    std::vector<double> phy_q;
    std::vector<double> phy_v;
    std::vector<double> phy_a;

    // Physical joint samples for the multi-root inverse kinematics test.
    std::vector<std::vector<double>> phy_ik_samples;

    // Golden reference values (checked only when has_golden_reference is true).
    bool has_golden_reference{false};
    std::vector<double> out_pos_expected;
    std::vector<double> out_vel_expected;
    std::vector<double> out_acc_expected;
    std::vector<double> tau_expected;
};

auto createUrModel(const UrTestConfig &cfg) -> std::unique_ptr<aris::dynamic::Model> {
    aris::dynamic::UrParam param;
    param.H1 = 0.089159;
    param.W1 = 0.13585 - 0.1197 + 0.093;
    param.L1 = 0.425;
    param.L2 = 0.39225;
    param.H2 = -0.09465;
    param.W2 = 0.0823;
    param.install_method = cfg.install_method;
    for (size_t i = 0; i < cfg.tool0_pe.size(); ++i) {
        param.tool0_pe[i] = cfg.tool0_pe[i];
        param.base2ref_pe[i] = cfg.base2ref_pe[i];
    }
    auto m = aris::dynamic::createModelUr(param);

    // 末端输出类型改为 4x4 齐次矩阵（PM），位姿回归比较时不受欧拉角包裹影响。
    m->generalMotionPool().at(0).setPosType(aris::dynamic::PosType::PM);
    m->init();

    // Apply motor scale factor/offset (physical <-> command conversion).
    for (auto &mot : m->motionPool()) {
        mot.setMpFactor(cfg.factor);
        mot.setMpOffset(cfg.offset);
    }

    // Apply the velocity-by-differentiation mode to the kinematic solvers.
    static_cast<aris::dynamic::UniversalSolver&>(m->solverPool().at(0)).setIfComputeVelByDiff(cfg.if_compute_vel_by_diff);
    static_cast<aris::dynamic::UniversalSolver&>(m->solverPool().at(1)).setIfComputeVelByDiff(cfg.if_compute_vel_by_diff);

    // Widen joint limits to cover the IK samples (plus margin) so every
    // analytic IK root is reachable in the multi-root tests.
    const int n_mot = static_cast<int>(m->inputPosSize());
    const double phy_margin = 20.0;
    for (int axis = 0; axis < n_mot; ++axis) {
        double min_phy = cfg.phy_ik_samples[0][axis];
        double max_phy = cfg.phy_ik_samples[0][axis];
        for (size_t i = 1; i < cfg.phy_ik_samples.size(); ++i) {
            min_phy = std::min(min_phy, cfg.phy_ik_samples[i][axis]);
            max_phy = std::max(max_phy, cfg.phy_ik_samples[i][axis]);
        }

        const double factor = m->motionPool().at(static_cast<aris::Size>(axis)).mpFactor();
        const double offset = m->motionPool().at(static_cast<aris::Size>(axis)).mpOffset();
        const double min_cmd = (min_phy - phy_margin) / factor - offset;
        const double max_cmd = (max_phy + phy_margin) / factor - offset;
        m->motionPool().at(static_cast<aris::Size>(axis)).setMinMp(min_cmd);
        m->motionPool().at(static_cast<aris::Size>(axis)).setMaxMp(max_cmd);
    }

    return m;
}

std::string peToString(const std::vector<double> &pe) {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < pe.size(); ++i) {
        if (i != 0) oss << ",";
        oss << pe[i];
    }
    oss << "]";
    return oss.str();
}

// The parameter matrix exercised by every ModelSolverUr test. Extend the
// dimensions below (motor scale, install method, tool0/base2ref offsets) to
// run the same test flows over more configurations.
auto ur_test_configs() -> std::vector<UrTestConfig> {
    struct MotorScale { double factor; double offset; };
    const std::array<MotorScale, 3> scales{{
        {0.1, 3.0},
        {0.2, -1.5},
        {1.0, 0.0},
    }};

    const std::array<int, 4> install_methods{0, 1, 2, 3};

    const std::vector<double> zero_pe{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const std::vector<double> tool0_pe{-0.005, 0.05, 0.0005, 0.1, 0.03, 0.15};
    const std::vector<double> base2ref_pe{0.013, -0.15, 0.1, 0.01, 0.02, 0.2};

    // Frame-offset dimension: zero vs non-zero. Add more pairs here as needed.
    const std::vector<std::vector<double>> tool0s{zero_pe, tool0_pe};
    const std::vector<std::vector<double>> base2refs{zero_pe, base2ref_pe};

    // Shared test data: physical input trajectory, IK samples, and golden
    // references. Every test flow reads from here.
    const std::vector<double> phy_q{-0.14, 0.11, -0.09, 0.16, -0.12, 0.07};
    const std::vector<double> phy_v{0.025, -0.018, 0.021, -0.015, 0.013, -0.011};
    const std::vector<double> phy_a{-0.032, 0.027, -0.022, 0.019, -0.016, 0.014};

    const double two_pi = 2.0 * aris::PI;
    const std::vector<std::vector<double>> phy_ik_samples{
        {0.05, -0.10, 0.20, -0.30, 0.40, -0.50},
        {-0.20, 0.15, -0.10, 0.25, -0.35, 0.45},
        {0.30, 0.20, -0.15, -0.10, 0.05, 0.00},
        {two_pi + 0.30, -0.25, 0.20, -two_pi - 0.40, 0.15, -0.05},
    };

    const std::vector<double> out_pos_expected{0.073418907191431307, 0.18239762681842445, 0.80887723303246817, 6.1092869809501833, -1.32116056256423, 4.6255283870689334};
    const std::vector<double> out_vel_expected{-0.010813777434918556, 0.002846120816297221, 0.00091941271231262933, -0.0021767231075832693, -0.022840620994553064, 0.038025720285703002};
    const std::vector<double> out_acc_expected{0.017950634052707765, -0.0046699378289260475, -0.0015104478043674549, 0.0046370614223827595, 0.037629090863995608, -0.04805458265728018};
    const std::vector<double> tau_expected{-0.22836218100051897, 1.6475325932243239, 3.3493437853224926, 3.4784168873267931, -0.1442579360727938, 0.03858765658378447};

    const std::array<bool, 2> vel_diff_modes{false, true};

    std::vector<UrTestConfig> configs;
    configs.reserve(scales.size() * install_methods.size() * tool0s.size() * vel_diff_modes.size());

    for (const auto &scale : scales) {
        for (const int install : install_methods) {
            for (size_t f = 0; f < tool0s.size(); ++f) {
                for (const bool vel_diff : vel_diff_modes) {
                    UrTestConfig cfg;
                    cfg.factor = scale.factor;
                    cfg.offset = scale.offset;
                    cfg.install_method = install;
                    cfg.if_compute_vel_by_diff = vel_diff;
                    cfg.tool0_pe = tool0s[f];
                    cfg.base2ref_pe = base2refs[f];
                    cfg.phy_q = phy_q;
                    cfg.phy_v = phy_v;
                    cfg.phy_a = phy_a;
                    cfg.phy_ik_samples = phy_ik_samples;
                    cfg.out_pos_expected = out_pos_expected;
                    cfg.out_vel_expected = out_vel_expected;
                    cfg.out_acc_expected = out_acc_expected;
                    cfg.tau_expected = tau_expected;
                    cfg.has_golden_reference = !vel_diff && (install == 0) && (tool0s[f] == zero_pe) && (base2refs[f] == zero_pe);
                    cfg.name = "factor=" + std::to_string(scale.factor)
                        + " offset=" + std::to_string(scale.offset)
                        + " install=" + std::to_string(install)
                        + " tool0=" + peToString(cfg.tool0_pe)
                        + " base2ref=" + peToString(cfg.base2ref_pe)
                        + " vel_diff=" + std::to_string(vel_diff);
                    configs.push_back(std::move(cfg));
                }
            }
        }
    }
    return configs;
}

// 对一组物理关节采样点，跑完整的多根逆解流程：
// 无状态/有状态 FK->IK 回归、显式根枚举、自动根选择、根覆盖率。
// 物理->命令换算通过模型各运动轴自身的 mp_factor/mp_offset 完成。
void runMultiRootIkFlow(aris::dynamic::Model &m,
                        const std::vector<std::vector<double>> &phy_samples) {
    const auto root_num = m.inverseRootNumber();
    ASSERT_GT(root_num, 0);
    std::vector<int> root_covered_stateless(static_cast<size_t>(root_num), 0);
    std::vector<int> root_covered_stateful(static_cast<size_t>(root_num), 0);

    for (const auto &phy_q : phy_samples) {
        std::vector<double> cmd_q(m.inputPosSize());
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m.motionPool().at(i).mpInternal2mp(phy_q[i]);
        }

        std::vector<double> out_pos(m.outputPosSize());
        ASSERT_EQ(m.forwardKinematics(cmd_q.data(), out_pos.data(), nullptr, cmd_q.data()), 0);

        std::int64_t root_of_cmd_q{-1};
        ASSERT_EQ(m.getWhichInverseRoot(out_pos.data(), cmd_q.data(), &root_of_cmd_q), 0);

        // 奇异位形（关节退化为多个解）：isSingular 需要模型状态位于 cmd_q。
        m.setInputPos(cmd_q.data());
        ASSERT_EQ(m.forwardKinematics(), 0);
        const bool singular = m.isSingular(1e-6);

        std::vector<std::pair<std::int64_t, std::vector<double>>> candidates;
        candidates.reserve(static_cast<size_t>(root_num));

        // 1) Stateless API: inverseKinematics(output, input, which_root, current_input)
        for (std::int64_t root = 0; root < root_num; ++root) {
            std::vector<double> cmd_q_back_direct(cmd_q.size(), 0.0);
            std::vector<double> out_pos_recheck(out_pos.size());
            auto this_root = root;

            if (m.inverseKinematics(out_pos.data(), cmd_q_back_direct.data(), &this_root, cmd_q.data()) != 0) {
                continue;
            }

            root_covered_stateless[static_cast<size_t>(root)] = 1;
            ASSERT_EQ(m.forwardKinematics(cmd_q_back_direct.data(), out_pos_recheck.data(), nullptr), 0);
            EXPECT_TRUE(aris::dynamic::s_is_equal(out_pos.size(), out_pos.data(), out_pos_recheck.data(), 1e-7));

            candidates.emplace_back(root, cmd_q_back_direct);

            // 精确关节恢复只在非奇异位形成立（奇异处关节退化）。
            if (root == root_of_cmd_q && !singular) {
                EXPECT_TRUE(aris::dynamic::s_is_equal(cmd_q.size(), cmd_q.data(), cmd_q_back_direct.data(), 1e-9));
            }
        }

        if (candidates.empty()) {
            // 肩部奇异死区（r < W1）：闭式 IK 对当前位形无解，跳过该采样点。
            continue;
        }

        // Stateless auto-root should follow current_input（奇异位形下根退化，跳过）。
        if (!singular && candidates.size() >= 2U) {
            for (size_t ti = 0; ti < candidates.size(); ++ti) {
                const auto &target = candidates[ti];
                const auto &distractor = candidates[(ti + 1U) % candidates.size()];

                m.setInputPos(distractor.second.data());
                ASSERT_EQ(m.forwardKinematics(), 0);

                std::vector<double> result_direct(cmd_q.size(), 0.0);
                ASSERT_EQ(m.inverseKinematics(out_pos.data(), result_direct.data(), nullptr, target.second.data()), 0);

                // 自动根应收敛到 current_input 所在支路（目标解）；用解的距离校验
                // 而非根编号——奇异附近根编号分类存在歧义。
                EXPECT_TRUE(aris::dynamic::s_is_equal(cmd_q.size(), target.second.data(), result_direct.data(), 1e-6));
            }
        }

        // 2) Stateful API: inverseKinematics()
        for (std::int64_t root = 0; root < root_num; ++root) {
            std::vector<double> cmd_q_back_state(cmd_q.size(), 0.0);
            std::vector<double> out_pos_recheck(out_pos.size());
            auto this_root = root;

            m.setWhichInverseRoot(&this_root);
            m.setInputPos(cmd_q.data());
            m.setOutputPos(out_pos.data());
            if (m.inverseKinematics() != 0) {
                continue;
            }
            m.getInputPos(cmd_q_back_state.data());

            root_covered_stateful[static_cast<size_t>(root)] = 1;
            ASSERT_EQ(m.forwardKinematics(cmd_q_back_state.data(), out_pos_recheck.data(), nullptr), 0);
            EXPECT_TRUE(aris::dynamic::s_is_equal(out_pos.size(), out_pos.data(), out_pos_recheck.data(), 1e-7));

            // 精确关节恢复只在非奇异位形成立（奇异处关节退化）。
            if (root == root_of_cmd_q && !singular) {
                EXPECT_TRUE(aris::dynamic::s_is_equal(cmd_q.size(), cmd_q.data(), cmd_q_back_state.data(), 1e-9));
            }
        }

        // Stateful auto-root should choose the nearest initial guess（奇异位形下根退化，跳过）。
        if (!singular) for (const auto &cand : candidates) {
            std::vector<double> initial(cmd_q.size(), 0.0), result(cmd_q.size(), 0.0);
            std::int64_t auto_root{-1};
            for (size_t i = 0; i < initial.size(); ++i) {
                initial[i] = cand.second[i] + (i % 2 == 0 ? 1e-4 : -1e-4);
            }

            m.setWhichInverseRoot(&auto_root);
            m.setInputPos(initial.data());
            m.setOutputPos(out_pos.data());
            ASSERT_EQ(m.inverseKinematics(), 0);
            m.getInputPos(result.data());

            // 自动根应收敛到最近的初值支路（cand.second），用解的距离校验。
            EXPECT_TRUE(aris::dynamic::s_is_equal(cmd_q.size(), cand.second.data(), result.data(), 1e-6));
        }
    }

    // 覆盖检查：整组采样点累计后，8 个根应都被覆盖过（单个采样点可能只有部分根）。
    const auto covered_stateless = std::count(root_covered_stateless.begin(), root_covered_stateless.end(), 1);
    const auto covered_stateful = std::count(root_covered_stateful.begin(), root_covered_stateful.end(), 1);
    EXPECT_EQ(covered_stateless, static_cast<std::int64_t>(root_num));
    EXPECT_EQ(covered_stateful, static_cast<std::int64_t>(root_num));
}

// 粗网格采样：每个轴取若干档位，笛卡尔积生成关节空间采样点。
std::vector<std::vector<double>> coarseGridIkSamples(size_t n_axis, const std::vector<double> &levels) {
    std::vector<std::vector<double>> samples;
    std::vector<size_t> idx(n_axis, 0);
    std::vector<double> q(n_axis, 0.0);
    while (true) {
        for (size_t a = 0; a < n_axis; ++a) q[a] = levels[idx[a]];
        samples.push_back(q);
        size_t a = 0;
        while (a < n_axis && ++idx[a] == levels.size()) { idx[a] = 0; ++a; }
        if (a == n_axis) break;
    }
    return samples;
}

TEST(ModelSolverUr, InverseKinematicsCombinedFlow) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);
        runMultiRootIkFlow(*m, p.phy_ik_samples);
    }
}

// 用粗网格采样替代手挑的 p.phy_ik_samples，跑完全相同的多根逆解流程。
TEST(ModelSolverUr, InverseKinematicsCoarseGrid) {
    const std::vector<std::vector<double>> samples = coarseGridIkSamples(6, {-1.5, -0.75, 0.0, 0.75, 1.5});

    // 位置多根逆解只与几何有关：factor/offset 仅缩放命令值、vel_diff 仅影响速度，
    // 对 8 根结构与可达性没有影响。这里只保留几何维度（install × tool0/base2ref），
    // 避免 3（scale）× 2（vel_diff）的 6 倍冗余。
    for (const auto &p : ur_test_configs()) {
        if (p.factor != 1.0 || p.offset != 0.0 || p.if_compute_vel_by_diff) continue;

        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);
        runMultiRootIkFlow(*m, samples);
    }
}

TEST(ModelSolverUr, VelocityConsistency) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        std::vector<double> cmd_q(m->inputPosSize());
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
        }

        m->setInputPos(cmd_q.data());
        ASSERT_EQ(m->forwardKinematics(), 0);

        const double inv_tol = 1e-8;

        std::vector<double> cmd_v_ref(m->inputVelSize(), 0.0);
        for (aris::Size i = 0; i < cmd_v_ref.size(); ++i) {
            cmd_v_ref[i] = m->motionPool().at(i).mvInternal2mv(p.phy_v[i]);
        }

        // ---- Stateful velocity round trip: forward then inverse ----
        m->setInputVel(cmd_v_ref.data());
        ASSERT_EQ(m->forwardKinematicsVel(), 0);
        std::vector<double> out_vel_stateful(m->outputVelSize(), 0.0);
        m->getOutputVel(out_vel_stateful.data());

        std::vector<double> cmd_v_stateful(cmd_v_ref.size(), 0.0);
        ASSERT_EQ(m->inverseKinematicsVel(), 0);
        m->getInputVel(cmd_v_stateful.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_v_ref.size()), 1, cmd_v_ref.data(), cmd_v_stateful.data(), inv_tol));

        // ---- Pollute internal velocity state ----
        // Dirty output velocity pollutes the inverse solver's internal state.
        std::vector<double> out_vel_dirty(m->outputVelSize(), 79.99);
        m->setOutputVel(out_vel_dirty.data());
        ASSERT_EQ(m->inverseKinematicsVel(), 0);

        // Dirty input velocity pollutes the forward solver's internal state.
        std::vector<double> cmd_v_dirty(cmd_v_ref.size(), 79.99);
        m->setInputVel(cmd_v_dirty.data());
        ASSERT_EQ(m->forwardKinematicsVel(), 0);

        // ---- Stateless velocity round trip: forward then inverse ----
        std::vector<double> out_vel_stateless(m->outputVelSize(), 0.0);
        ASSERT_EQ(m->forwardKinematicsVel(cmd_v_ref.data(), out_vel_stateless.data()), 0);

        std::vector<double> cmd_v_stateless(cmd_v_ref.size(), 0.0);
        ASSERT_EQ(m->inverseKinematicsVel(out_vel_stateless.data(), cmd_v_stateless.data()), 0);
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_v_ref.size()), 1, cmd_v_ref.data(), cmd_v_stateless.data(), inv_tol));

        // Stateful and stateless forward solves should agree on output velocity.
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(out_vel_stateful.size()), 1, out_vel_stateful.data(), out_vel_stateless.data(), 1e-6));
    }
}

TEST(ModelSolverUr, JacobianConsistency) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        std::vector<double> cmd_q(m->inputPosSize());
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
        }

        m->setInputPos(cmd_q.data());
        ASSERT_EQ(m->forwardKinematics(), 0);

        // Compute the analytic Jacobians at the current pose.
        auto &inv = dynamic_cast<aris::dynamic::InverseKinematicSolver&>(m->solverPool().at(0));
        auto &fwd = dynamic_cast<aris::dynamic::ForwardKinematicSolver&>(m->solverPool().at(1));
        inv.cptJacobi();
        fwd.cptJacobi();

        const auto m_out = m->outputVelSize();
        const auto n_in = m->inputVelSize();

        // Jf * Ji should equal the identity matrix.
        std::vector<double> jf_ji(m_out * m_out, 0.0), I(m_out * m_out, 0.0);
        for (size_t i = 0; i < m_out; ++i) I[i * m_out + i] = 1.0;
        aris::dynamic::s_mm(m_out, m_out, n_in, fwd.Jf(), inv.Ji(), jf_ji.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(m_out * m_out, jf_ji.data(), I.data(), 1e-6));

        // Verify velocity mapping consistency between Jacobian and solver APIs.
        std::vector<double> out_vel_target(m_out, 0.0);
        for (size_t i = 0; i < out_vel_target.size(); ++i) {
            out_vel_target[i] = (i % 2 == 0) ? (0.12 + 0.03 * i) : (-0.08 - 0.02 * i);
        }

        std::vector<double> cmd_v_from_jac(n_in, 0.0), cmd_v_from_ikvel(n_in, 0.0);
        aris::dynamic::s_mm(n_in, 1, m_out, inv.Ji(), out_vel_target.data(), cmd_v_from_jac.data());

        m->setOutputVel(out_vel_target.data());
        ASSERT_EQ(m->inverseKinematicsVel(), 0);
        m->getInputVel(cmd_v_from_ikvel.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(n_in, 1, cmd_v_from_jac.data(), cmd_v_from_ikvel.data(), 1e-5));

        std::vector<double> out_vel_from_jac(m_out, 0.0), out_vel_from_fkvel(m_out, 0.0);
        aris::dynamic::s_mm(m_out, 1, n_in, fwd.Jf(), cmd_v_from_ikvel.data(), out_vel_from_jac.data());

        m->setInputVel(cmd_v_from_ikvel.data());
        ASSERT_EQ(m->forwardKinematicsVel(), 0);
        m->getOutputVel(out_vel_from_fkvel.data());

        EXPECT_TRUE(aris::dynamic::s_is_equal(m_out, 1, out_vel_target.data(), out_vel_from_jac.data(), 1e-6));
        EXPECT_TRUE(aris::dynamic::s_is_equal(m_out, 1, out_vel_target.data(), out_vel_from_fkvel.data(), 1e-6));
        EXPECT_TRUE(aris::dynamic::s_is_equal(m_out, 1, out_vel_from_jac.data(), out_vel_from_fkvel.data(), 1e-6));

        // Per-column basis verification: unit velocity on each output axis round-trips
        // through inverse/forward kinematic velocity.
        for (size_t col = 0; col < m_out; ++col) {
            std::vector<double> out_vel_unit(m_out, 0.0);
            out_vel_unit[col] = 1.0;

            m->setOutputVel(out_vel_unit.data());
            ASSERT_EQ(m->inverseKinematicsVel(), 0);
            std::vector<double> cmd_v_unit(n_in, 0.0);
            m->getInputVel(cmd_v_unit.data());

            m->setInputVel(cmd_v_unit.data());
            ASSERT_EQ(m->forwardKinematicsVel(), 0);
            std::vector<double> out_vel_recheck(m_out, 0.0);
            m->getOutputVel(out_vel_recheck.data());
            EXPECT_TRUE(aris::dynamic::s_is_equal(m_out, 1, out_vel_unit.data(), out_vel_recheck.data(), 1e-6));
        }
    }
}

TEST(ModelSolverUr, AccelerationConsistency) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        std::vector<double> cmd_q(m->inputPosSize());
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
        }

        m->setInputPos(cmd_q.data());
        ASSERT_EQ(m->forwardKinematics(), 0);

        const double acc_tol = 1e-8;

        std::vector<double> cmd_v_ref(m->inputVelSize(), 0.0);
        for (aris::Size i = 0; i < cmd_v_ref.size(); ++i) {
            cmd_v_ref[i] = m->motionPool().at(i).mvInternal2mv(p.phy_v[i]);
        }
        std::vector<double> cmd_a_ref(m->inputAccSize(), 0.0);
        for (aris::Size i = 0; i < cmd_a_ref.size(); ++i) {
            cmd_a_ref[i] = m->motionPool().at(i).maInternal2ma(p.phy_a[i]);
        }

        // Establish the velocity state required by the acceleration solvers.
        m->setInputVel(cmd_v_ref.data());
        ASSERT_EQ(m->forwardKinematicsVel(), 0);

        // ---- Stateful acceleration round trip: forward then inverse ----
        m->setInputAcc(cmd_a_ref.data());
        ASSERT_EQ(m->forwardKinematicsAcc(), 0);
        std::vector<double> out_acc_stateful(m->outputAccSize(), 0.0);
        m->getOutputAcc(out_acc_stateful.data());

        std::vector<double> cmd_a_stateful(cmd_a_ref.size(), 0.0);
        ASSERT_EQ(m->inverseKinematicsAcc(), 0);
        m->getInputAcc(cmd_a_stateful.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_a_ref.size()), 1, cmd_a_ref.data(), cmd_a_stateful.data(), acc_tol));

        // ---- Pollute internal acceleration state ----
        // Dirty output acceleration pollutes the inverse solver's internal state.
        std::vector<double> out_acc_dirty(m->outputAccSize(), 79.99);
        m->setOutputAcc(out_acc_dirty.data());
        ASSERT_EQ(m->inverseKinematicsAcc(), 0);

        // Dirty input acceleration pollutes the forward solver's internal state.
        std::vector<double> cmd_a_dirty(cmd_a_ref.size(), 79.99);
        m->setInputAcc(cmd_a_dirty.data());
        ASSERT_EQ(m->forwardKinematicsAcc(), 0);

        // ---- Stateless acceleration round trip: forward then inverse ----
        std::vector<double> out_acc_stateless(m->outputAccSize(), 0.0);
        ASSERT_EQ(m->forwardKinematicsAcc(cmd_a_ref.data(), out_acc_stateless.data()), 0);

        std::vector<double> cmd_a_stateless(cmd_a_ref.size(), 0.0);
        ASSERT_EQ(m->inverseKinematicsAcc(out_acc_stateless.data(), cmd_a_stateless.data()), 0);
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_a_ref.size()), 1, cmd_a_ref.data(), cmd_a_stateless.data(), acc_tol));

        // Stateful and stateless forward solves should agree on output acceleration.
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(out_acc_stateful.size()), 1, out_acc_stateful.data(), out_acc_stateless.data(), 1e-6));
    }
}

TEST(ModelSolverUr, DynamicsConsistency) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        std::vector<double> cmd_q(m->inputPosSize());
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
        }

        std::vector<double> cmd_v_ref(m->inputVelSize(), 0.0);
        for (aris::Size i = 0; i < cmd_v_ref.size(); ++i) {
            cmd_v_ref[i] = m->motionPool().at(i).mvInternal2mv(p.phy_v[i]);
        }
        std::vector<double> cmd_a_ref(m->inputAccSize(), 0.0);
        for (aris::Size i = 0; i < cmd_a_ref.size(); ++i) {
            cmd_a_ref[i] = m->motionPool().at(i).maInternal2ma(p.phy_a[i]);
        }

        // Establish the pose and velocity state required by the dynamics solvers.
        m->setInputPos(cmd_q.data());
        ASSERT_EQ(m->forwardKinematics(), 0);
        m->setInputVel(cmd_v_ref.data());
        ASSERT_EQ(m->forwardKinematicsVel(), 0);

        const double dyn_tol = 1e-8;

        // ---- Stateful dynamics round trip: inverse then forward ----
        m->setInputAcc(cmd_a_ref.data());
        ASSERT_EQ(m->inverseDynamics(), 0);
        std::vector<double> tau_stateful(m->inputFceSize(), 0.0);
        m->getInputFce(tau_stateful.data());

        std::vector<double> acc_stateful(cmd_a_ref.size(), 0.0);
        m->setInputFce(tau_stateful.data());
        ASSERT_EQ(m->forwardDynamics(), 0);
        m->getInputAcc(acc_stateful.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_a_ref.size()), 1, cmd_a_ref.data(), acc_stateful.data(), dyn_tol));

        // ---- Pollute internal dynamics state ----
        // Dirty acceleration pollutes the inverse dynamics solver's internal state.
        std::vector<double> cmd_a_dirty(cmd_a_ref.size(), 79.99);
        m->setInputAcc(cmd_a_dirty.data());
        ASSERT_EQ(m->inverseDynamics(), 0);

        // Dirty force pollutes the forward dynamics solver's internal state.
        std::vector<double> tau_dirty(m->inputFceSize(), 79.99);
        m->setInputFce(tau_dirty.data());
        ASSERT_EQ(m->forwardDynamics(), 0);

        // ---- Stateless dynamics round trip: inverse then forward ----
        std::vector<double> tau_stateless(m->inputFceSize(), 0.0);
        ASSERT_EQ(m->inverseDynamics(cmd_a_ref.data(), tau_stateless.data()), 0);
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(tau_stateful.size()), 1, tau_stateful.data(), tau_stateless.data(), dyn_tol));

        std::vector<double> acc_stateless(cmd_a_ref.size(), 0.0);
        ASSERT_EQ(m->forwardDynamics(tau_stateless.data(), acc_stateless.data()), 0);
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(cmd_a_ref.size()), 1, cmd_a_ref.data(), acc_stateless.data(), dyn_tol));

        // Stateful and stateless dynamics should agree on acceleration.
        EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(acc_stateful.size()), 1, acc_stateful.data(), acc_stateless.data(), dyn_tol));
    }
}

TEST(ModelSolverUr, DynamicMatrixConsistency) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        const int n = static_cast<int>(m->inputAccSize());
        const int nf = static_cast<int>(m->inputFceSize());

        const double eps = 1e-6;

        std::vector<double> cmd_v_buf(n, 0.0), cmd_a_test_buf(n, 0.0);
        for (aris::Size i = 0; i < cmd_v_buf.size(); ++i) {
            cmd_v_buf[i] = m->motionPool().at(i).mvInternal2mv(p.phy_v[i]);
            cmd_a_test_buf[i] = m->motionPool().at(i).maInternal2ma(p.phy_a[i]);
        }
        const double *cmd_v = cmd_v_buf.data();
        const double *cmd_a_test = cmd_a_test_buf.data();

        std::vector<double> cmd_q_buf(m->inputPosSize());
        for (aris::Size i = 0; i < cmd_q_buf.size(); ++i) {
            cmd_q_buf[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
        }
        double *cmd_q = cmd_q_buf.data();

        // Update part pose/velocity before each dynamics call; otherwise the
        // solver runs on the stale initial (singular) pose.
        auto updatePose = [&]() {
            EXPECT_TRUE(m->forwardKinematics() == 0);
            EXPECT_TRUE(m->forwardKinematicsVel() == 0);
        };

        std::vector<double> h(nf, 0.0), a_zero(n, 0.0);
        m->setInputPos(cmd_q);
        m->setInputVel(cmd_v);
        m->setInputAcc(a_zero.data());
        updatePose();
        EXPECT_TRUE(m->inverseDynamics() == 0);
        m->getInputFce(h.data());

        std::vector<double> M(nf * n, 0.0);
        for (int col = 0; col < n; ++col) {
            std::vector<double> a_eps(n, 0.0), tau_eps(nf, 0.0);
            a_eps[col] = eps;

            m->setInputPos(cmd_q);
            m->setInputVel(cmd_v);
            m->setInputAcc(a_eps.data());
            updatePose();
            EXPECT_TRUE(m->inverseDynamics() == 0);
            m->getInputFce(tau_eps.data());

            for (int row = 0; row < nf; ++row) {
                M[row * n + col] = (tau_eps[row] - h[row]) / eps;
            }
        }

        std::vector<double> tau_model(nf, 0.0), tau_mat(nf, 0.0), cmd_a_vec(n, 0.0);
        for (int i = 0; i < n; ++i) cmd_a_vec[i] = cmd_a_test[i];

        m->setInputPos(cmd_q);
        m->setInputVel(cmd_v);
        m->setInputAcc(cmd_a_vec.data());
        updatePose();
        EXPECT_TRUE(m->inverseDynamics() == 0);
        m->getInputFce(tau_model.data());

        for (int row = 0; row < nf; ++row) {
            double sum = h[row];
            for (int col = 0; col < n; ++col) sum += M[row * n + col] * cmd_a_vec[col];
            tau_mat[row] = sum;
        }
        EXPECT_TRUE(aris::dynamic::s_is_equal(nf, 1, tau_model.data(), tau_mat.data(), 5e-5));

        m->setInputPos(cmd_q);
        m->setInputVel(cmd_v);
        m->setInputFce(tau_model.data());
        updatePose();
        EXPECT_TRUE(m->forwardDynamics() == 0);
        std::vector<double> cmd_a_fd(n, 0.0);
        m->getInputAcc(cmd_a_fd.data());
        EXPECT_TRUE(aris::dynamic::s_is_equal(n, 1, cmd_a_vec.data(), cmd_a_fd.data(), 5e-5));
    }
}

TEST(ModelSolverUr, VelAccForceRoundTrip) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        const auto n_mot = static_cast<int>(m->inputPosSize());
        std::vector<double> cmd_q(n_mot), cmd_v(n_mot), cmd_a(n_mot);
        for (aris::Size i = 0; i < cmd_q.size(); ++i) {
            cmd_q[i] = m->motionPool().at(i).mpInternal2mp(p.phy_q[i]);
            cmd_v[i] = m->motionPool().at(i).mvInternal2mv(p.phy_v[i]);
            cmd_a[i] = m->motionPool().at(i).maInternal2ma(p.phy_a[i]);
        }

        std::vector<double> out_pos(m->outputPosSize()), out_vel(m->outputVelSize()), out_acc(m->outputAccSize()), tau(m->inputFceSize());

        // Forward kinematics / dynamics.
        m->setInputPos(cmd_q.data());
        m->setInputVel(cmd_v.data());
        m->setInputAcc(cmd_a.data());
        EXPECT_TRUE(m->forwardKinematics() == 0);
        EXPECT_TRUE(m->forwardKinematicsVel() == 0);
        EXPECT_TRUE(m->forwardKinematicsAcc() == 0);
        EXPECT_TRUE(m->inverseDynamics() == 0);
        m->getOutputPos(out_pos.data());
        m->getOutputVel(out_vel.data());
        m->getOutputAcc(out_acc.data());
        m->getInputFce(tau.data());

        if (p.has_golden_reference) {
            double out_pos_pm_expected[16];
            aris::dynamic::s_pos2pm(aris::dynamic::PosType::PE321, p.out_pos_expected.data(), out_pos_pm_expected);
            EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(out_pos.size()), 1, out_pos_pm_expected, out_pos.data(), 1e-12));
            EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(out_vel.size()), 1, p.out_vel_expected.data(), out_vel.data(), 1e-12));
            EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(out_acc.size()), 1, p.out_acc_expected.data(), out_acc.data(), 1e-12));
            EXPECT_TRUE(aris::dynamic::s_is_equal(static_cast<int>(tau.size()), 1, p.tau_expected.data(), tau.data(), 1e-9));
        }

        // Inverse kinematics / inverse kinematics vel+acc / forward dynamics.
        std::int64_t which_root{0};
        EXPECT_TRUE(m->getWhichInverseRoot(out_pos.data(), cmd_q.data(), &which_root) == 0);

        std::vector<double> cmd_q_back(n_mot), cmd_v_back(n_mot), cmd_a_back(n_mot), cmd_a_fd(n_mot);
        EXPECT_TRUE(m->inverseKinematics(out_pos.data(), cmd_q_back.data(), &which_root, cmd_q.data()) == 0);

        m->setWhichInverseRoot(&which_root);
        m->setOutputPos(out_pos.data());
        EXPECT_TRUE(m->inverseKinematics() == 0);
        m->setOutputVel(out_vel.data());
        m->setOutputAcc(out_acc.data());
        EXPECT_TRUE(m->inverseKinematicsVel() == 0);
        EXPECT_TRUE(m->inverseKinematicsAcc() == 0);
        m->getInputVel(cmd_v_back.data());
        m->getInputAcc(cmd_a_back.data());

        m->setInputPos(cmd_q.data());
        m->setInputVel(cmd_v_back.data());
        m->setInputFce(tau.data());
        EXPECT_TRUE(m->forwardDynamics() == 0);
        m->getInputAcc(cmd_a_fd.data());

        std::vector<double> phy_q_back(n_mot), phy_v_back(n_mot), phy_a_back(n_mot), phy_a_fd(n_mot);
        for (aris::Size i = 0; i < phy_q_back.size(); ++i) {
            phy_q_back[i] = m->motionPool().at(i).mp2mpInternal(cmd_q_back[i]);
            phy_v_back[i] = m->motionPool().at(i).mv2mvInternal(cmd_v_back[i]);
            phy_a_back[i] = m->motionPool().at(i).ma2maInternal(cmd_a_back[i]);
            phy_a_fd[i] = m->motionPool().at(i).ma2maInternal(cmd_a_fd[i]);
        }
        for (int i = 0; i < n_mot; ++i) {
            const double d = std::remainder(phy_q_back[i] - p.phy_q[i], 2.0 * aris::PI);
            EXPECT_NEAR(d, 0.0, 1e-10);
            EXPECT_NEAR(phy_v_back[i], p.phy_v[i], 1e-10);
            EXPECT_NEAR(phy_a_back[i], p.phy_a[i], 1e-10);
            EXPECT_NEAR(phy_a_fd[i], p.phy_a[i], 1e-9);
        }
    }
}

TEST(ModelSolverUr, InverseRootContinuity) {
    for (const auto &p : ur_test_configs()) {
        SCOPED_TRACE(p.name);

        auto m = createUrModel(p);

        const auto n_mot = m->inputPosSize();
        const double sweep_min = -aris::PI;
        const double sweep_max = aris::PI;
        const double step = aris::PI / 90.0;
        const auto total_steps = static_cast<std::int64_t>(std::round((sweep_max - sweep_min) / step));

        // 奇异判定阈值：默认 1e-7 只在奇异点本身触发，扫掠步长下会漏检；
        // 放宽到 1e-2 可覆盖「采样点 → 奇异点」之间的近奇异邻域（正常位形
        // 雅可比的主元为 O(1)，降到 1e-2 以下即视为近奇异）。
        const double singular_tol = 1e-2;

        int total_switches = 0;

        // 非扫掠轴固定的基准位形集合：覆盖关节空间的不同区域，
        // 避免只在 p.phy_q 附近测试。
        const std::vector<std::vector<double>> base_poses{
            p.phy_q,
            { 1.2,  1.0,  0.8,  0.6,  0.4,  0.2},
            {-1.2, -1.0, -0.8, -0.6, -0.4, -0.2},
            { 0.9, -0.9,  0.7, -0.7,  0.5, -0.5},
        };

        // 对每个基准位形，依次扫掠每一根轴（min → max，每步 +step），
        // 检查相邻采样点之间的根编号切换是否发生在近奇异位形。
        for (const auto &base : base_poses) {
            for (aris::Size axis = 0; axis < n_mot; ++axis) {
                std::int64_t prev_root = -1;
                bool has_prev = false;
                bool prev_singular = false;
                std::vector<double> prev_cmd_q(n_mot, 0.0);

                for (std::int64_t s = 0; s <= total_steps; ++s) {
                    const double sweep_val = sweep_min + step * s;

                    std::vector<double> phy_q(n_mot);
                    for (aris::Size j = 0; j < n_mot; ++j) phy_q[j] = base[j];
                    phy_q[axis] = sweep_val;

                    std::vector<double> cmd_q(n_mot);
                    for (aris::Size i = 0; i < n_mot; ++i) {
                        cmd_q[i] = m->motionPool().at(i).mpInternal2mp(phy_q[i]);
                    }

                    // Forward kinematics of the sample.
                    std::vector<double> out_pos(m->outputPosSize());
                    ASSERT_EQ(m->forwardKinematics(cmd_q.data(), out_pos.data(), nullptr, cmd_q.data()), 0);

                    // Inverse kinematics, tracking the branch via the previous solution.
                    const double *guess = has_prev ? prev_cmd_q.data() : cmd_q.data();
                    std::vector<double> cmd_q_back(n_mot);
                    if (m->inverseKinematics(out_pos.data(), cmd_q_back.data(), nullptr, guess) != 0) {
                        // Shoulder-singular dead zone: the closed-form IK has no
                        // solution here, so continuity tracking restarts afterwards.
                        has_prev = false;
                        continue;
                    }

                    // Round trip: forward kinematics of the IK result recovers the pose.
                    // 奇异点处的位姿恢复存在约 1e-8 的浮点误差，故用 1e-7 容差。
                    std::vector<double> out_pos_recheck(m->outputPosSize());
                    ASSERT_EQ(m->forwardKinematics(cmd_q_back.data(), out_pos_recheck.data(), nullptr), 0);
                    EXPECT_TRUE(aris::dynamic::s_is_equal(out_pos.size(), out_pos.data(), out_pos_recheck.data(), 1e-7));

                    // Singularity of the current configuration (pose must be set first).
                    m->setInputPos(cmd_q.data());
                    ASSERT_EQ(m->forwardKinematics(), 0);
                    const bool singular = m->isSingular(singular_tol);

                    std::int64_t root = -1;
                    ASSERT_EQ(m->getWhichInverseRoot(out_pos.data(), cmd_q_back.data(), &root), 0);

                    if (has_prev && root != prev_root) {
                        ++total_switches;
                        // 根编号切换必须发生在近奇异位形（当前或前一采样点）。
                        EXPECT_TRUE(singular || prev_singular)
                            << "root switched from " << prev_root << " to " << root
                            << " at axis=" << axis << " sweep=" << sweep_val
                            << " singular(cur)=" << singular << " singular(prev)=" << prev_singular;
                    }

                    prev_root = root;
                    prev_singular = singular;
                    prev_cmd_q = cmd_q_back;
                    has_prev = true;
                }
            }
        }

        // The sweep must actually exercise at least one root switch per config.
        EXPECT_GT(total_switches, 0);
    }
}

} // namespace
