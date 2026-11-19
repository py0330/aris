#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <algorithm>
#include <limits>
#include <sstream>
#include <regex>
#include <type_traits>
#include <array>

#include "aris/dynamic/model.hpp"
#include "aris/dynamic/model_solver.hpp"
#include "aris/dynamic/mechanism_seven_axis5.hpp"
#include "aris/dynamic/kinematics.hpp"
#include "aris/core/reflection.hpp"

namespace aris::dynamic{
	struct SevenAxisInverseKinematicSolver5::Imp {
		int which_root_{ 0 };
		SevenAxisParam5 seven_axis_param;
		union
		{
			struct { Part* GR, * L1, * L2, * L3, * L4, * L5, * L6, * L7; };
			Part* parts[8]{ nullptr };
		};
		union
		{
			struct { RevoluteJoint* R1, * R2, * R3, * R4, * R5, * R6, * R7; };
			RevoluteJoint* joints[7]{ nullptr };
		};
		union
		{
			struct { Motion* M1, * M2, * M3, * M4, * M5, * M6, * M7; };
			Motion* motions[7]{ nullptr };
		};
		GeneralMotion* EE{ nullptr };
	};

	auto createModelSevenAxis5(const SevenAxisParam5 &param)->std::unique_ptr<aris::dynamic::Model>{
		std::unique_ptr<aris::dynamic::Model> model = std::make_unique<aris::dynamic::Model>();

		model->setName("SevenAxis5");
		model->setMechanismType("SevenAxis5");

		////////////////////////////  DH  /////////////////////////////
		model->variablePool().add<aris::dynamic::MatrixVariable>("dh", aris::core::Matrix({ param.d1, param.d3, param.d5, param.d7 }));
		model->variablePool().add<aris::dynamic::MatrixVariable>("tool0_pe", aris::core::Matrix(1, 6, param.tool0_pe));
		model->variablePool().add<aris::dynamic::StringVariable>("tool0_pe_type", param.tool0_pe_type.empty() ? std::string("321") : param.tool0_pe_type);
		model->variablePool().add<aris::dynamic::MatrixVariable>("base_pe", aris::core::Matrix(1, 6, param.base2ref_pe));
		model->variablePool().add<aris::dynamic::StringVariable>("base_pe_type", param.base2ref_pe_type.empty() ? std::string("321") : param.base2ref_pe_type);
		model->variablePool().add<aris::dynamic::MatrixVariable>("axis_range", aris::core::Matrix(1, 7, param.axis_range));
		model->variablePool().add<aris::dynamic::MatrixVariable>("install_method", aris::core::Matrix(1, 1, param.install_method));

		////////////////////////////  ENVIRONMENTS  /////////////////////////////
		const double gravity[6]{ 0.0,0.0,-9.8,0.0,0.0,0.0 };
		model->environment().setGravity(gravity);

		////////////////////////////  EE  /////////////////////////////
		// 末端法兰位于末端链（z 方向叠加 d1+d3+d5+d7）处 //
		const double axis_7_pe[]{ 0.0, 0.0, param.d1 + param.d3 + param.d5 + param.d7, 0.0, 0.0 ,0.0 };
		double axis_7_pm[16];
		double ee_i_pm[16], ee_i_wrt_axis_7_pm[16];
		double ee_j_pm[16]{ 1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1 };

		s_pe2pm(axis_7_pe, axis_7_pm, "321");
		s_pe2pm(param.tool0_pe, ee_i_wrt_axis_7_pm, param.tool0_pe_type.empty() ? "321" : param.tool0_pe_type.c_str());
		s_pm2pm(axis_7_pm, ee_i_wrt_axis_7_pm, ee_i_pm);

		////////////////////////////  PARTS  /////////////////////////////
		const double default_iv[10]{ 1,0,0,0,0,0,0,0,0,0 };
		auto &p1 = model->partPool().add<Part>("L1", param.iv_vec.size() == 7 ? param.iv_vec[0].data() : default_iv);
		auto &p2 = model->partPool().add<Part>("L2", param.iv_vec.size() == 7 ? param.iv_vec[1].data() : default_iv);
		auto &p3 = model->partPool().add<Part>("L3", param.iv_vec.size() == 7 ? param.iv_vec[2].data() : default_iv);
		auto &p4 = model->partPool().add<Part>("L4", param.iv_vec.size() == 7 ? param.iv_vec[3].data() : default_iv);
		auto &p5 = model->partPool().add<Part>("L5", param.iv_vec.size() == 7 ? param.iv_vec[4].data() : default_iv);
		auto &p6 = model->partPool().add<Part>("L6", param.iv_vec.size() == 7 ? param.iv_vec[5].data() : default_iv);
		auto &p7 = model->partPool().add<Part>("L7", param.iv_vec.size() == 7 ? param.iv_vec[6].data() : default_iv, ee_i_pm);

		////////////////////////////  JOINTS  /////////////////////////////
		// 转轴序列 z-x-z-x-z-x-y，d1 为基座偏移，d3/d5/d7 为相对上一关节的 z 方向偏移 //
		const double j1_pos[3]{ 0.0, 0.0, param.d1 };
		const double j2_pos[3]{ 0.0, 0.0, param.d1 };
		const double j3_pos[3]{ 0.0, 0.0, param.d1 };
		const double j4_pos[3]{ 0.0, 0.0, param.d1 + param.d3 };
		const double j5_pos[3]{ 0.0, 0.0, param.d1 + param.d3 };
		const double j6_pos[3]{ 0.0, 0.0, param.d1 + param.d3 + param.d5 };
		const double j7_pos[3]{ 0.0, 0.0, param.d1 + param.d3 + param.d5 + param.d7 };

		const double j1_axis[3]{ 0.0, 0.0, 1.0 };
		const double j2_axis[3]{ 1.0, 0.0, 0.0 };
		const double j3_axis[3]{ 0.0, 0.0, 1.0 };
		const double j4_axis[3]{ 1.0, 0.0, 0.0 };
		const double j5_axis[3]{ 0.0, 0.0, 1.0 };
		const double j6_axis[3]{ 1.0, 0.0, 0.0 };
		const double j7_axis[3]{ 0.0, 1.0, 0.0 };

		auto &j1 = model->addRevoluteJoint(p1, model->ground(), j1_pos, j1_axis);
		auto &j2 = model->addRevoluteJoint(p2, p1, j2_pos, j2_axis);
		auto &j3 = model->addRevoluteJoint(p3, p2, j3_pos, j3_axis);
		auto &j4 = model->addRevoluteJoint(p4, p3, j4_pos, j4_axis);
		auto &j5 = model->addRevoluteJoint(p5, p4, j5_pos, j5_axis);
		auto &j6 = model->addRevoluteJoint(p6, p5, j6_pos, j6_axis);
		auto &j7 = model->addRevoluteJoint(p7, p6, j7_pos, j7_axis);

		////////////////////////////  MOTIONS  /////////////////////////////
		auto &m1 = model->addMotion(j1);
		auto &m2 = model->addMotion(j2);
		auto &m3 = model->addMotion(j3);
		auto &m4 = model->addMotion(j4);
		auto &m5 = model->addMotion(j5);
		auto &m6 = model->addMotion(j6);
		auto &m7 = model->addMotion(j7);

		m1.setRotateRange(param.axis_range[0]);
		m2.setRotateRange(param.axis_range[1]);
		m3.setRotateRange(param.axis_range[2]);
		m4.setRotateRange(param.axis_range[3]);
		m5.setRotateRange(param.axis_range[4]);
		m6.setRotateRange(param.axis_range[5]);
		m7.setRotateRange(param.axis_range[6]);

		const double default_mot_frc[3]{0.0, 0.0, 0.0};

		m1.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[0].data() : default_mot_frc);
		m2.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[1].data() : default_mot_frc);
		m3.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[2].data() : default_mot_frc);
		m4.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[3].data() : default_mot_frc);
		m5.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[4].data() : default_mot_frc);
		m6.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[5].data() : default_mot_frc);
		m7.setFrcCoe(param.mot_frc_vec.size() == 7 ? param.mot_frc_vec[6].data() : default_mot_frc);

		////////////////////////////  EES  /////////////////////////////
		auto &makI = p7.addMarker("tool0");
		auto &makJ = model->ground().addMarker("wobj0", ee_j_pm);
		auto &ee = model->generalMotionPool().add<aris::dynamic::GeneralMotion>("ee", &makI, &makJ, false);
		auto &arm_mot = model->generalMotionPool().add<aris::dynamic::Motion>("arm_mot", m5.makI(), m5.makJ(), 5);

		////////////////////////////  INSTALL METHODS  /////////////////////////////
		double install_pm_relative[16];
		switch (param.install_method) {
		case 0:
			s_eye(4, install_pm_relative);
			break;
		case 1:
			s_eye(4, install_pm_relative);
			s_rmx(aris::PI, install_pm_relative, 4);
			break;
		case 2: {
			double pe[6]{ 0,0,0,aris::PI , aris::PI / 2 , 0, };
			s_pe2pm(pe, install_pm_relative, "123");
			break;
		}
		case 3: {
			s_eye(4, install_pm_relative);
			s_rmy(aris::PI / 2, install_pm_relative, 4);
			break;
		}
		default:
			THROW_FILE_LINE("INVALID value for install method");
		}
		double install_pm[16];
		s_pm_dot_pm(install_pm_relative, *j1.makJ()->prtPm(), install_pm);
		j1.makJ()->setPrtPm(install_pm);

		////////////////////////////  ROBOT POSITION  /////////////////////////////
		double robot_pm[16];
		s_pe2pm(param.base2ref_pe, robot_pm, param.base2ref_pe_type.empty() ? "321" : param.base2ref_pe_type.c_str());

		p1.setPm(s_pm_dot_pm(robot_pm, *p1.pm()));
		p2.setPm(s_pm_dot_pm(robot_pm, *p2.pm()));
		p3.setPm(s_pm_dot_pm(robot_pm, *p3.pm()));
		p4.setPm(s_pm_dot_pm(robot_pm, *p4.pm()));
		p5.setPm(s_pm_dot_pm(robot_pm, *p5.pm()));
		p6.setPm(s_pm_dot_pm(robot_pm, *p6.pm()));
		p7.setPm(s_pm_dot_pm(robot_pm, *p7.pm()));
		j1.makJ()->setPrtPm(s_pm_dot_pm(robot_pm, *j1.makJ()->prtPm()));
		ee.makJ()->setPrtPm(s_pm_dot_pm(robot_pm, *ee.makJ()->prtPm()));

		////////////////////////////  TOOLS WOBJS  /////////////////////////////
		for (int i = 1; i < 17; ++i)
			p7.addMarker("tool" + std::to_string(i), *ee.makI()->prtPm());
		for (int i = 1; i < 33; ++i) 
			model->ground().markerPool().add<aris::dynamic::Marker>("wobj" + std::to_string(i), *ee.makJ()->prtPm());

		////////////////////////////  SOLVERS  /////////////////////////////
		auto &inverse_kinematic = model->solverPool().add<aris::dynamic::SevenAxisInverseKinematicSolver5>();
		auto &forward_kinematic = model->solverPool().add<aris::dynamic::SerialForwardKinematicSolver>();
		auto &inverse_dynamic = model->solverPool().add<aris::dynamic::InverseDynamicSolver>();
		auto &forward_dynamic = model->solverPool().add<aris::dynamic::ForwardDynamicSolver>();
		inverse_kinematic.imp_->seven_axis_param = param;
		inverse_kinematic.setWhichRoot(8);

		////////////////////////////  TOPOLOGY  /////////////////////////////
		for (auto &m : model->motionPool())m.activate(true);
		for (auto &gm : model->generalMotionPool())gm.activate(false);
		for (auto &f : model->forcePool())f.activate(false);

		model->init();
		return model;
	}

	// 反解函数 //
	auto sevenAxisInverse5(const void* para, const double* ee_pos, const double* current_input, std::int64_t which_root, double* input)->int{
        // 七轴机器人构型：
        //
        //      EE
        //      o        y      ---
        //                       |
        //                       d7
        //                       |
        //     ---       x      ---
        //      |        z       |
        //                       d5
        //                       |
        //     ---       x      ---                                                            
        //                       |
        //                       d3
        //      |        z       |   
        //     ---       x      ---
        //      |        z    
        //                       d1
        //     BASE
        //
        //  A 坐标系为前3轴的交点， z 轴和 1 轴平行， y 轴和 2 轴平行
        //  D 坐标系为 5 7 两根轴零位时的交点，零位下与 A 坐标系方向一致
        //
        
        
        // 七根转轴产生的位姿运动：
        // pm1 = [c1,-s1, 0, 0,
        // 	   s1, c1, 0, 0,
        // 	    0,  0, 1, 0,
        // 	    0,  0, 0, 1,];
        //
        // pm2 = [  1,  0,  0, 0,
        // 	     0, c2,-s2, 0,
        // 	     0, s2, c2, 0,
        // 	     0,  0,  0, 1,];
        //
        // pm3 = [c3,-s3, 0, 0,
        // 	   s3, c3, 0, 0,
        // 	    0,  0, 1, 0,
        // 	    0,  0, 0, 1,];
        //
        // pm4 = [  1,  0,  0, 0,
        // 	     0, c4,-s4, d3*s4,
        // 	     0, s4, c4, d3*(1-c4),
        // 	     0,  0,  0, 1,];
        //
        // pm5 = [c5,-s5, 0, 0,
        // 	   s5, c5, 0, 0,
        // 	    0,  0, 1, 0,
        // 	    0,  0, 0, 1,];
        //
        // pm6 = [  1,  0,  0, 0,
        // 	     0, c6,-s6, (d3+d5)*s6,
        // 	     0, s6, c6, (d3+d5)*(1-c6),
        // 	     0,  0,  0, 1,];
        //
        // pm7 = [c7, 0, s7, -(d3+d5+d7)*s7,
        // 	    0, 1,  0, 0,
        //       -s7, 0, c7, (d3+d5+d7)*(1-c7),
        // 	    0, 0,  0, 1,];

        // 后四根转轴产生的位姿运动：
        // inv_pm7 = [c7, 0,-s7, 0,
        // 	    0, 1,  0, 0,
        //        s7, 0, c7, 0,
        // 	    0, 0,  0, 1,];
        //
        // inv_pm6 = [  1,  0,  0, 0,
        // 	     0, c6, s6, (d3+d5)*s6,
        // 	     0,-s6, c6, -(d3+d5)*(1-c6),
        // 	     0,  0,  0, 1,];
        //
        // inv_pm5 = [c5,s5, 0, 0,
        // 	  -s5,c5, 0, 0,
        // 	    0, 0, 1, 0,
        // 	    0, 0, 0, 1,];
        //
        // inv_pm4 = [  1,  0,  0, 0,
        // 	     0, c4, s4, d3*s4,
        // 	     0,-s4, c4, -d3*(1-c4),
        // 	     0,  0,  0, 1,];

        // 假设 x，y，z 为 A 在 D 下的坐标，有：
        // [x,y,z,1]' = inv_pm7*inv_pm6*inv_pm5*inv_pm4*[0;0;-(d3+d5+d7);1]
        //
        // 上式展开，并做如下变化可得（t6 = tan（q6））： 
        //
        //                              -d3*s4*s5    == x*c7+z*s7
        //       d7 + d5*c6 + d3*c4*c6 - d3*s4*c5*s6 == x*s7-z*c7
        //   -d7*t6 - d5*s6 - d3*c4*s6 - d3*s4*c5*c6 == y - d7*t6
        // 
        // 1-3式两侧平方和，可以消去 q7 与 q5 影响，可得：
        // A = (2*d3*d5*c6 + 2*d3*d7);
        // B = (x*x+z*z+y*y-d3^2-d5^2-d7^2)*c6 - 2*y*d7*s6 - 2*d5*d7;
        // q4 = acos(B/A) or -acos(B/A)
        // 
        // 进一步：
        // C = -d3*s4*c6;
        // D = y + d5*s6 + d3*c4*s6;
        // q5 = acos(D/C) or -acos(D/C)
        //
        // 进一步：
        // E = -d3*s4*s5;
        // F = d7 + d5*c6 + d3*c4*c6 - d3*s4*c5*s6;
        // q7 = atan2((E*z + F*x),(E*x - F*z));
        //
        // 求出 q4, q5, q6, q7 后，可以求得：
        // rm4567 = rm4*rm5*rm6*rm7
        // rm123 = rm4567'*rm_ee
        // 
        // [q1,q2,q3] = s_rm2re(313)

        
		auto& param = *reinterpret_cast<const SevenAxisParam5*>(para);
		const double* ee_pm = ee_pos;
		const double axis_angle = ee_pos[16];

		const double d1 = param.d1; // 基座偏移（法兰盘到基础坐标系）
		const double d3 = param.d3; // 第一段连杆偏移
		const double d5 = param.d5; // 第二段连杆偏移
		const double d7 = param.d7; // 第三段连杆偏移

		// A 在 ground 中的位姿（base2ref 叠加基座偏移 d1），以及 tool0 相对 D 的位姿 //
		double pm_A_in_Ground[16], pm_A_in_Base[16], pm_tem[16];
		s_pe2pm(param.base2ref_pe, pm_A_in_Ground, param.base2ref_pe_type.empty() ? "321" : param.base2ref_pe_type.c_str());
		double a_pe[6]{ 0.0, 0.0, d1, 0.0, 0.0, 0.0 };
		s_pe2pm(a_pe, pm_A_in_Base, "321");
		s_pm_dot_pm(pm_A_in_Ground, pm_A_in_Base, pm_tem);
		std::copy(pm_tem, pm_tem + 16, pm_A_in_Ground);
		double pm_EE_in_D[16];
		s_pe2pm(param.tool0_pe, pm_EE_in_D, param.tool0_pe_type.empty() ? "321" : param.tool0_pe_type.c_str());

		// EE 在 A 中，再去除 tool0 得 D 在 A 中 //
		double E_in_A[16];
		s_inv_pm_dot_pm(pm_A_in_Ground, ee_pm, E_in_A);
		double D_in_A[16];
		s_pm_dot_inv_pm(E_in_A, pm_EE_in_D, D_in_A);

		// x,y,z = A 在 D 中的坐标 //
		double A_in_D[16];
		s_inv_pm(D_in_A, A_in_D);
		const double x = A_in_D[3], y = A_in_D[7], z = A_in_D[11];

		double q[7]{ 0 };

		// 冗余自由度：q6 = 轴角 //
		q[5] = axis_angle;
		const double c6 = std::cos(q[5]), s6 = std::sin(q[5]);

		// 求 q4 //
		const double A = 2 * d3*d5*c6 + 2 * d3*d7;
		const double B = (x*x + z*z + y*y - d3*d3 - d5*d5 - d7*d7)*c6 - 2 * y*d7*s6 - 2 * d5*d7;
		if (std::abs(A) < 1e-12) return -1;
		const double cq4 = B / A;
		if (cq4 > 1.0 || cq4 < -1.0) return -1;
		q[3] = (which_root & 0x01) ? -std::acos(cq4) : std::acos(cq4);
		const double s4 = std::sin(q[3]), c4 = std::cos(q[3]);

		// 求 q5 //
		const double C = -d3*s4*c6;
		const double D = y + d5*s6 + d3*c4*s6;
		if (std::abs(C) < 1e-12) return -1;
		const double cq5 = D / C;
		if (cq5 > 1.0 || cq5 < -1.0) return -1;
		q[4] = (which_root & 0x02) ? -std::acos(cq5) : std::acos(cq5);
		const double s5 = std::sin(q[4]), c5 = std::cos(q[4]);

		// 求 q7 //
		const double E = -d3*s4*s5;
		const double F = d7 + d5*c6 + d3*c4*c6 - d3*s4*c5*s6;
		if (std::abs(E*x - F*z) < 1e-12 && std::abs(E*z + F*x) < 1e-12)
			q[6] = current_input[6];
		else
			q[6] = std::atan2(E*z + F*x, E*x - F*z);

		// 求 q1,q2,q3：rm4567 = Rx(q4)*Rz(q5)*Rx(q6)*Ry(q7) //
		double rm4[9], rm5[9], rm6[9], rm7[9], rm45[9], rm456[9], rm4567[9];
		s_rmx(q[3], rm4);
		s_rmz(q[4], rm5);
		s_rmx(q[5], rm6);
		s_rmy(q[6], rm7);
		s_mm(3, 3, 3, rm4, rm5, rm45);
		s_mm(3, 3, 3, rm45, rm6, rm456);
		s_mm(3, 3, 3, rm456, rm7, rm4567);

		// rm123 = R_D * rm4567'（R_D = R123 * R4567）//
		const double R_D[9]{ D_in_A[0], D_in_A[1], D_in_A[2], D_in_A[4], D_in_A[5], D_in_A[6], D_in_A[8], D_in_A[9], D_in_A[10] };
		double rm123[9];
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c) {
				double sum = 0.0;
				for (int k = 0; k < 3; ++k) sum += R_D[r * 3 + k] * rm4567[c * 3 + k];
				rm123[r * 3 + c] = sum;
			}

		s_rm2re(rm123, q, "313");

		// 313 欧拉奇异点（q2≈0 或 π）用当前值锚定 q3 //
		if (q[1] < 1e-6) {
			q[0] = q[0] + q[2] - current_input[2];
			q[2] = current_input[2];
		}
		else if (q[1] > PI - 1e-6) {
			q[0] = -(q[2] - q[0] - current_input[2]);
			q[2] = current_input[2];
		}
		else if (which_root & 0x04) {
			// 313 欧拉的另一个解：a+π, 2π-b, c+π //
			q[0] = q[0] > PI ? q[0] - PI : q[0] + PI;
			q[1] = 2 * PI - q[1];
			q[2] = q[2] > PI ? q[2] - PI : q[2] + PI;
		}

		// 归一化到 [-π, π] //
		for (int i = 0; i < 7; ++i) {
			while (q[i] > PI) q[i] -= 2 * PI;
			while (q[i] < -PI) q[i] += 2 * PI;
		}

		s_vc(7, q, input);
		return 0;
	}

	// 反解函数（q5 作为独立变量）//
	// 与 sevenAxisInverse5 的区别：冗余变量从 q6（轴角）换成 q5（第 5 轴，腕部 z 轴）。
	// 此时 ee_pos[16] 存放的是 q5（而非 q6）。
	//
	// 位置方程（x,y,z = A 在 D 中的坐标，只依赖 q4~q7）：
	//   x*c7 + z*s7 = -d3*s4*s5
	//   y = -d5*s6 - d3*(s6*c4 + s4*c5*c6)
	//   x*s7 - z*c7 = d7 + d5*c6 + d3*(c6*c4 - s4*c5*s6)
	// 由 (2) 与距离方程 (= (1)²+(2)²+(3)²) 构成关于 (c4,s4) 的线性方程组，再用 c4²+s4²=1 消元，
	// 得到只含 q6 的一元四次方程（最多 4 个实根），然后依次求 q4、q7、q1~q3。
	//
	// 支数：q6 有最多 4 个实根（bit 0x01|0x02 选根），313 欧拉有 2 支（bit 0x04），共 8 组解。

	// ---------------------- Ferrari 法：固定槽位身份的求根辅助 ---------------------- //
	// 目的：给四次方程的 4 个根一个【不随其它根是否存在而改变】的槽位身份，使 which_root
	// 能稳定地跟踪同一个根（详见 sevenAxisInverse5Q5 第四步注释）。
	//
	// 二次方程 a·x²+b·x+c=0：把「+√判别式」根放 out[0]、「-√判别式」根放 out[1]。
	static void solveQuadraticSlots(double a, double b, double c, double out[2], bool valid[2]) {
		valid[0] = valid[1] = false;
		if (std::abs(a) < 1e-300) {
			if (std::abs(b) > 1e-300) { out[0] = -c / b; valid[0] = true; }
			return;
		}
		const double disc = b * b - 4 * a * c;
		if (disc < 0.0) return;
		const double sq = std::sqrt(disc);
		out[0] = (-b + sq) / (2 * a);   // “+” 根
		out[1] = (-b - sq) / (2 * a);   // “-” 根
		valid[0] = valid[1] = true;
	}
	// 三次方程 a·t³+b·t²+c·t+d=0 的 3 个固定槽位（Cardano）：
	//   disc>0：唯一实根在 slot0，slot1/2 复根（无效）
	//   disc<0：三个实根 slot0/1/2（三角式 k=0,1,2）
	//   disc=0：slot0 单根、slot1 二重根、slot2 无效
	static void solveCubicSlots(double a, double b, double c, double d, double out[3], bool valid[3]) {
		valid[0] = valid[1] = valid[2] = false;
		if (std::abs(a) < 1e-300) {
			double q2[2]; bool v2[2];
			solveQuadraticSlots(b, c, d, q2, v2);
			if (v2[0]) { out[0] = q2[0]; valid[0] = true; }
			if (v2[1]) { out[1] = q2[1]; valid[1] = true; }
			return;
		}
		const double A = b / a, B = c / a, C = d / a;
		const double p = B - A * A / 3.0;
		const double q = 2 * A * A * A / 27.0 - A * B / 3.0 + C;
		const double disc = q * q / 4.0 + p * p * p / 27.0;
		if (disc > 0.0) {
			const double s = std::sqrt(disc);
			const double u = std::cbrt(-q / 2.0 + s);
			const double v = std::cbrt(-q / 2.0 - s);
			out[0] = u + v - A / 3.0; valid[0] = true;
		}
		else if (disc < 0.0) {
			const double rr = std::sqrt(-p * p * p / 27.0);
			const double phi = std::acos(std::max(-1.0, std::min(1.0, -q / (2 * rr))));
			const double base = 2 * std::sqrt(-p / 3.0);
			for (int k = 0; k < 3; ++k) {
				out[k] = base * std::cos(phi / 3.0 - 2 * PI * k / 3.0) - A / 3.0;
				valid[k] = true;
			}
		}
		else {
			const double y1 = 2 * std::cbrt(-q / 2.0);
			const double y2 = -std::cbrt(-q / 2.0);
			out[0] = y1 - A / 3.0; valid[0] = true;
			out[1] = y2 - A / 3.0; valid[1] = true;
		}
	}
	// 四次方程 a4·t⁴+a3·t³+a2·t²+a1·t+a0=0 的 4 个固定槽位（Ferrari）：
	// 化到降幂形式 y⁴+p·y²+q·y+r=0（t = y - a3/(4a4)），分解 (y²+αy+β)(y²-αy+γ)=0，
	//   slot0/1 = y²+αy+β 的 + / - 根，  slot2/3 = y²-αy+γ 的 + / - 根。
	// 每个槽位是否实根只取决于自己的判别式（α²-4β 或 α²-4γ），与其它槽位无关。
	static void solveQuarticSlots(double a4, double a3, double a2, double a1, double a0, double out[4], bool valid[4]) {
		valid[0] = valid[1] = valid[2] = valid[3] = false;
		// 相对退化判据：a4 相对系数尺度可忽略时，四次已退化为更低次。
		// 注意本 IK 中 Q(c6)=A²-B²(1-c6²)，a4=A2²+B1² 且 a3=2(A2A1+B1B0)：
		// a4≈0 ⟹ A2=B1=0 ⟹ a3=0（平方和同时为零），故直接退化为二次，
		// 不存在“真正的三次”中间态。直接按二次处理，可避免 a4≈0 时
		// Ferrari 平移 A/4=a3/(4a4)→∞ 的灾难性相消。
		{
			const double scale = std::max({ std::abs(a0), std::abs(a1), std::abs(a2), std::abs(a3), std::abs(a4) });
			if (std::abs(a4) <= 1e-14 * scale) {
				// 退化为二次：结果恒为 [A, B, invalid, invalid] ——
				//   slot0/1 = 两个有限根（判别式 ≥0 时），
				//   slot2/3 保持 invalid：那是对应趋向 ±∞ 的两个根（超界，已不存在）。
				// solveQuadraticSlots 只写 out[0..1]/valid[0..1]，valid[2]/valid[3] 保持上面的 false。
				solveQuadraticSlots(a2, a1, a0, out, valid);
				return;
			}
		}
		const double A = a3 / a4, B = a2 / a4, C = a1 / a4, D = a0 / a4;
		const double p = B - 3 * A * A / 8.0;
		const double q = C - A * B / 2.0 + A * A * A / 8.0;
		const double r = D - A * C / 4.0 + A * A * B / 16.0 - 3 * A * A * A * A / 256.0;
		if (std::abs(q) < 1e-14 * std::max({ 1.0, std::abs(p), std::abs(r) })) {
			// 双二次：y⁴ + p·y² + r = 0，令 u = y² → u² + p·u + r = 0 //
			double u[2]; bool vu[2];
			solveQuadraticSlots(1.0, p, r, u, vu);
			if (vu[0] && u[0] >= 0.0) { const double s = std::sqrt(u[0]); out[0] = s; out[1] = -s; valid[0] = valid[1] = true; }
			if (vu[1] && u[1] >= 0.0) { const double s = std::sqrt(u[1]); out[2] = s; out[3] = -s; valid[2] = valid[3] = true; }
		}
		else {
			// 预解三次：m³ + 2p·m² + (p²-4r)·m - q² = 0，取最大正实根 m //
			double m[3]; bool vm[3];
			solveCubicSlots(1.0, 2 * p, p * p - 4 * r, -q * q, m, vm);
			double mm = -1.0;
			for (int i = 0; i < 3; ++i)
				if (vm[i] && m[i] > 1e-12 && m[i] > mm) mm = m[i];
			if (mm < 0.0) return;
			const double alpha = std::sqrt(mm);
			const double beta = (p + mm - q / alpha) / 2.0;
			const double gamma = (p + mm + q / alpha) / 2.0;
			double y2[2]; bool v2[2];
			solveQuadraticSlots(1.0, alpha, beta, y2, v2);
			if (v2[0]) { out[0] = y2[0]; valid[0] = true; }
			if (v2[1]) { out[1] = y2[1]; valid[1] = true; }
			solveQuadraticSlots(1.0, -alpha, gamma, y2, v2);
			if (v2[0]) { out[2] = y2[0]; valid[2] = true; }
			if (v2[1]) { out[3] = y2[1]; valid[3] = true; }
		}
		// y → t = y - A/4 //
		for (int i = 0; i < 4; ++i) if (valid[i]) out[i] -= A / 4.0;
	}

	auto sevenAxisInverse5Q5(const void* para, const double* ee_pos, const double* current_input, std::int64_t which_root, double* input)->int{
		auto& param = *reinterpret_cast<const SevenAxisParam5*>(para);
		const double* ee_pm = ee_pos;
		const double q5_given = ee_pos[16];  // 独立变量：q5

		const double d1 = param.d1; // 基座偏移（法兰盘到基础坐标系）
		const double d3 = param.d3; // 第一段连杆偏移
		const double d5 = param.d5; // 第二段连杆偏移
		const double d7 = param.d7; // 第三段连杆偏移

		// A 在 ground 中的位姿（base2ref 叠加基座偏移 d1），以及 tool0 相对 D 的位姿 //
		double pm_A_in_Ground[16], pm_A_in_Base[16], pm_tem[16];
		s_pe2pm(param.base2ref_pe, pm_A_in_Ground, param.base2ref_pe_type.empty() ? "321" : param.base2ref_pe_type.c_str());
		double a_pe[6]{ 0.0, 0.0, d1, 0.0, 0.0, 0.0 };
		s_pe2pm(a_pe, pm_A_in_Base, "321");
		s_pm_dot_pm(pm_A_in_Ground, pm_A_in_Base, pm_tem);
		std::copy(pm_tem, pm_tem + 16, pm_A_in_Ground);
		double pm_EE_in_D[16];
		s_pe2pm(param.tool0_pe, pm_EE_in_D, param.tool0_pe_type.empty() ? "321" : param.tool0_pe_type.c_str());

		// EE 在 A 中，再去除 tool0 得 D 在 A 中 //
		double E_in_A[16];
		s_inv_pm_dot_pm(pm_A_in_Ground, ee_pm, E_in_A);
		double D_in_A[16];
		s_pm_dot_inv_pm(E_in_A, pm_EE_in_D, D_in_A);

		// x,y,z = A 在 D 中的坐标 //
		double A_in_D[16];
		s_inv_pm(D_in_A, A_in_D);
		const double x = A_in_D[3], y = A_in_D[7], z = A_in_D[11];

		double q[7]{ 0 };

		// 独立变量：q5 //
		q[4] = q5_given;
		const double s5 = std::sin(q[4]), c5 = std::cos(q[4]);

		const double K = x*x + y*y + z*z;
		const double alpha = std::atan2(z, x);

		// ==================================================================== //
		// 求 q6：一元四次方程 num(q6) = 0
		// ==================================================================== //
		//
		// 第一步：由位置方程消去 q4，得到只含 q6 的方程。
		//
		// 位置方程（x,y,z = A 在 D 中的坐标，只依赖 q4~q7）：
		//   x*c7 + z*s7 = -d3*s4*s5
		//   y = -d5*s6 - d3*(s6*c4 + s4*c5*c6)
		//   x*s7 - z*c7 = d7 + d5*c6 + d3*(c6*c4 - s4*c5*s6)
		//
		// 由第 2 式与距离方程 K = x²+y²+z²（三式平方和）构成关于 (c4,s4) 的线性方程组：
		//   [ -d3*s6,  -d3*c5*c6 ] [c4]   [ y + d5*s6 ]
		//   [   L,      -N       ] [s4] = [   P       ]
		// 其中
		//   L = d5 + d7*c6,
		//   N = d7*s6*c5,
		//   P = (K - d3² - d5² - d7² - 2·d5·d7·c6) / (2·d3)。
		//
		// Cramer 法则解出 c4,s4。注意：这里的 c4,s4 是线性方程组的解，即比值
		//   c4 = c4_num/det，  s4 = s4_num/det
		// 而不是某个角的 cos/sin！其中分母行列式（无零点）
		//   det = d3*c5*(d7 + d5*c6)        （= d3*s6*N + d3*c5*c6*L）
		//   c4_num = -N*(y + d5*s6) + d3*c5*c6*P
		//   s4_num = -d3*s6*P - L*(y + d5*s6)
		//
		// 位置方程只保证这个 (c4,s4) 满足那两式，却不保证它是单位圆上的点。
		// 只有当它确实来自某个真实转角 q4 时，才必须有 c4²+s4²=1（恒等式）。
		// 因此施加单位圆约束并通分：
		//   (c4_num/det)² + (s4_num/det)² = 1
		//   ⟺  num(q6) := c4_num² + s4_num² - det² = 0
		// num 是只含 q6 的一元方程（并非常等于 0，只在真实解处为 0）。
		//
		// 第二步：消去 s6，把三角方程化为 c6 的一元四次（c6 = cos q6 有界，避免 t=tan(q6/2) 在 q6=±π 处无界）。
		//
		// num 是 (c6,s6) 的四次三角多项式，按 s6 的奇偶拆成
		//   num(c6,s6) = A(c6) + s6·B(c6)，其中 A 是 c6 的二次、B 是 c6 的一次。
		// 由 num=0 得 s6 = -A/B，代入 s6² = 1-c6² 消元：
		//   Q(c6) := A² - B²(1-c6²) = 0，是 c6 的一元四次（c6 ∈ [-1,1] 有界、良态）。
		// 于是「求 num=0 的实根 q6」等价于「求 Q(c6)=0 的实根 c6*，再 s6* = -A(c6*)/B(c6*)，q6 = atan2(s6*, c6*)」。
		//
		// 第三步：数值提取 Q 的系数（多项式插值，避免展开数百字符的符号系数）。
		//
		// Q 由 5 个点的值唯一确定：在对称点 c6 ∈ {-1,-1/2,0,1/2,1} 上求值 Q(c6)，
		// 再解出 5 个系数。对称取点使偶次/奇次自动解耦，得到闭式公式（见下）。
		//
		// 第四步：用 Ferrari 法求 Q(c6)=0 的 4 个根，且保持【固定槽位身份】。
		//
		// 把 Q 化到降幂形式 y⁴+p·y²+q·y+r=0 后分解为 (y²+αy+β)(y²-αy+γ)=0，
		// 4 个根按槽位归属：slot0/1 = 第一个二次的 ± 根，slot2/3 = 第二个二次的 ± 根。
		// 每个槽位是否为实根只看自己的判别式，与其它槽位无关——因此 which_root 选中的槽位
		// 能稳定跟踪同一个根：即使另一个根消失（变复根），该槽位身份不变、不会“顶位”。
		// （从小到大排序则会让消失根之后的根整体前移，导致选根跳变。）
		// num 用 (c6,s6) 直接表达：num(c6,s6) = A(c6) + s6·B(c6)，A 二次、B 一次。
		auto num_cs = [&](double c6, double s6)->double {
			const double L = d5 + d7*c6;
			const double N = d7*s6*c5;
			const double P = (K - d3*d3 - d5*d5 - d7*d7 - 2 * d5*d7*c6) / (2 * d3);
			const double det = d3*c5*(d7 + d5*c6);
			const double c4_num = -N*(y + d5*s6) + d3*c5*c6*P;   // c4 的分子
			const double s4_num = -d3*s6*P - L*(y + d5*s6);      // s4 的分子
			return c4_num*c4_num + s4_num*s4_num - det*det;
		};
		// 提取 A(c6) = (num(c6,+s6)+num(c6,-s6))/2，B(c6) = (num(c6,+s6)-num(c6,-s6))/(2·s6)
		auto AB_at = [&](double c6, double& A, double& B)->void {
			const double s6 = std::sqrt(std::max(0.0, (1.0 - c6) * (1.0 + c6)));
			const double fp = num_cs(c6, s6), fm = num_cs(c6, -s6);
			A = (fp + fm) / 2.0;
			B = (fp - fm) / (2.0 * s6);
		};
		// Q(c6) = A² - B²(1-c6²)：消去 s6 后 c6 的一元四次。c6 ∈ [-1,1] 有界、良态。
		auto Qc_at = [&](double c6)->double {
			if (c6 >= 1.0 - 1e-12 || c6 <= -1.0 + 1e-12) {
				// c6=±1：s6=0，Q = A² = num(±1,0)²
				const double A = num_cs(c6 > 0.0 ? 1.0 : -1.0, 0.0);
				return A * A;
			}
			double A, B;
			AB_at(c6, A, B);
			return A * A - B * B * (1.0 - c6 * c6);
		};
		// 在 c6 = {-1, -0.5, 0, 0.5, 1} 采样 Q(c6) //
		double gc[5];
		{
			const double cs[5]{ -1.0, -0.5, 0.0, 0.5, 1.0 };
			for (int i = 0; i < 5; ++i) gc[i] = Qc_at(cs[i]);
		}
		// 由 5 个采样值闭式解出 Q(c6) = a4·c6⁴ + a3·c6³ + a2·c6² + a1·c6 + a0 的系数。
		// 对称取点使偶次/奇次解耦：
		//   常数项 a0 = f0；偶次 E1=(f+1+f-1)/2-a0=a2+a4, E2=(f+1/2+f-1/2)/2-a0=a2/4+a4/16
		//     → a4=(4/3)(E1-4E2), a2=E1-a4
		//   奇次 O1=(f+1-f-1)/2=a1+a3, O2=(f+1/2-f-1/2)/2=a1/2+a3/8
		//     → a3=(4/3)(O1-2O2), a1=O1-a3
		const double a0 = gc[2];
		const double E1 = (gc[4] + gc[0]) / 2 - a0;
		const double E2 = (gc[3] + gc[1]) / 2 - a0;
		const double a4 = (4.0 / 3.0) * (E1 - 4 * E2);
		const double a2 = E1 - a4;
		const double O1 = (gc[4] - gc[0]) / 2;
		const double O2 = (gc[3] - gc[1]) / 2;
		const double a3 = (4.0 / 3.0) * (O1 - 2 * O2);
		const double a1 = O1 - a3;

		// Ferrari 法求 Q(c6)=0 的 4 个【固定槽位】根（不做排序）。
		// 每个槽位是否为实根只看自己的判别式，与其它槽位无关——which_root 选中的槽位
		// 能稳定跟踪同一个根：即使另一个根消失（变复根），该槽位身份不变、不会顶位。
		double c6_slots[4]{ 0.0, 0.0, 0.0, 0.0 };
		bool slot_valid[4]{ false, false, false, false };
		solveQuarticSlots(a4, a3, a2, a1, a0, c6_slots, slot_valid);

		// which_root & 0x03 直接选槽位；该槽位是复根则无解 //
		const int q6_root_idx = static_cast<int>(which_root & 0x03);
		if (!slot_valid[q6_root_idx]) return -1;
		const double c6_root = std::max(-1.0, std::min(1.0, c6_slots[q6_root_idx]));
		// 由 num = A + s6·B = 0 恢复 s6 = -A/B，再 q6 = atan2(s6, c6) //
		double q6;
		{
			double A, B;
			AB_at(c6_root, A, B);
			if (std::abs(B) < 1e-12) {
				// 退化：B≈0（q6≈0 或 π），s6 取使 num 更接近 0 的一支
				const double s = std::sqrt(std::max(0.0, (1.0 - c6_root) * (1.0 + c6_root)));
				q6 = std::atan2(std::abs(num_cs(c6_root, s)) < std::abs(num_cs(c6_root, -s)) ? s : -s, c6_root);
			}
			else {
				q6 = std::atan2(-A / B, c6_root);
			}
		}

		// 轻量 Newton 精化（c6 代换下根已准确，不会串槽）//
		for (int it = 0; it < 6; ++it) {
			constexpr double h = 1e-7;
			const double f = num_cs(std::cos(q6), std::sin(q6));
			const double df = (num_cs(std::cos(q6 + h), std::sin(q6 + h)) - num_cs(std::cos(q6 - h), std::sin(q6 - h))) / (2 * h);
			if (std::abs(df) < 1e-300) break;
			q6 -= f / df;
			if (q6 > PI) q6 -= 2 * PI;
			else if (q6 < -PI) q6 += 2 * PI;
		}
		q[5] = q6;

		// 求 q4（每个 q6 唯一确定）//
		{
			const double s6 = std::sin(q[5]), c6 = std::cos(q[5]);
			const double L = d5 + d7*c6;
			const double N = d7*s6*c5;
			const double P = (K - d3*d3 - d5*d5 - d7*d7 - 2 * d5*d7*c6) / (2 * d3);
			const double det = d3*c5*(d7 + d5*c6);
			if (std::abs(det) < 1e-12) return -1;
			const double c4 = (-N*(y + d5*s6) + d3*c5*c6*P) / det;
			const double s4 = (-d3*s6*P - L*(y + d5*s6)) / det;
			q[3] = std::atan2(s4, c4);
		}

		// 求 q7：R*cos(q7-α)=-d3*s4*s5, R*sin(q7-α)=d7+d5*c6+d3*(c6*c4-s4*c5*s6) //
		{
			const double s4 = std::sin(q[3]), c4 = std::cos(q[3]);
			const double s6 = std::sin(q[5]), c6 = std::cos(q[5]);
			const double E = -d3*s4*s5;
			const double F = d7 + d5*c6 + d3*(c6*c4 - s4*c5*s6);
			if (std::abs(E) < 1e-12 && std::abs(F) < 1e-12)
				q[6] = current_input[6];
			else
				q[6] = alpha + std::atan2(F, E);
		}

		// 求 q1,q2,q3：rm4567 = Rx(q4)*Rz(q5)*Rx(q6)*Ry(q7) //
		double rm4[9], rm5[9], rm6[9], rm7[9], rm45[9], rm456[9], rm4567[9];
		s_rmx(q[3], rm4);
		s_rmz(q[4], rm5);
		s_rmx(q[5], rm6);
		s_rmy(q[6], rm7);
		s_mm(3, 3, 3, rm4, rm5, rm45);
		s_mm(3, 3, 3, rm45, rm6, rm456);
		s_mm(3, 3, 3, rm456, rm7, rm4567);

		// rm123 = R_D * rm4567'（R_D = R123 * R4567）//
		const double R_D[9]{ D_in_A[0], D_in_A[1], D_in_A[2], D_in_A[4], D_in_A[5], D_in_A[6], D_in_A[8], D_in_A[9], D_in_A[10] };
		double rm123[9];
		for (int r = 0; r < 3; ++r)
			for (int c = 0; c < 3; ++c) {
				double sum = 0.0;
				for (int k = 0; k < 3; ++k) sum += R_D[r * 3 + k] * rm4567[c * 3 + k];
				rm123[r * 3 + c] = sum;
			}

		s_rm2re(rm123, q, "313");

		// 313 欧拉奇异点（q2≈0 或 π）用当前值锚定 q3 //
		if (q[1] < 1e-6) {
			q[0] = q[0] + q[2] - current_input[2];
			q[2] = current_input[2];
		}
		else if (q[1] > PI - 1e-6) {
			q[0] = -(q[2] - q[0] - current_input[2]);
			q[2] = current_input[2];
		}
		else if (which_root & 0x04) {
			// 313 欧拉的另一个解：a+π, 2π-b, c+π //
			q[0] = q[0] > PI ? q[0] - PI : q[0] + PI;
			q[1] = 2 * PI - q[1];
			q[2] = q[2] > PI ? q[2] - PI : q[2] + PI;
		}

		// 归一化到 [-π, π] //
		for (int i = 0; i < 7; ++i) {
			while (q[i] > PI) q[i] -= 2 * PI;
			while (q[i] < -PI) q[i] += 2 * PI;
		}

		s_vc(7, q, input);
		return 0;
	}

	auto SevenAxisInverseKinematicSolver5::allocateMemory()->void{
		InverseKinematicSolver::allocateMemory();

		imp_->GR = &model()->partPool().at(0);
		imp_->L1 = &model()->partPool().at(1);
		imp_->L2 = &model()->partPool().at(2);
		imp_->L3 = &model()->partPool().at(3);
		imp_->L4 = &model()->partPool().at(4);
		imp_->L5 = &model()->partPool().at(5);
		imp_->L6 = &model()->partPool().at(6);
		imp_->L7 = &model()->partPool().at(7);

		imp_->R1 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(0));
		imp_->R2 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(1));
		imp_->R3 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(2));
		imp_->R4 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(3));
		imp_->R5 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(4));
		imp_->R6 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(5));
		imp_->R7 = dynamic_cast<RevoluteJoint*>(&model()->jointPool().at(6));

		imp_->M1 = &model()->motionPool().at(0);
		imp_->M2 = &model()->motionPool().at(1);
		imp_->M3 = &model()->motionPool().at(2);
		imp_->M4 = &model()->motionPool().at(3);
		imp_->M5 = &model()->motionPool().at(4);
		imp_->M6 = &model()->motionPool().at(5);
		imp_->M7 = &model()->motionPool().at(6);

		imp_->EE = dynamic_cast<GeneralMotion*>(&model()->generalMotionPool().at(0));

		// 从 variable_pool 恢复 DH 参数：
		// createModelSevenAxis5 里虽然把 param 缓存进了 Imp，但模型从 XML 反序列化
		// （真机加载 seven5.xml 的路径）时 Imp 不会自动填充，必须在此处重新读取，
		// 否则反解用的 d1/d3/d5/d7 全为 0，反解必然失败。
		if (auto dh = dynamic_cast<aris::dynamic::MatrixVariable*>(model()->findVariable("dh"))) {
			imp_->seven_axis_param.d1 = dh->data().data()[0];
			imp_->seven_axis_param.d3 = dh->data().data()[1];
			imp_->seven_axis_param.d5 = dh->data().data()[2];
			imp_->seven_axis_param.d7 = dh->data().data()[3];
		}
		if (auto tool0_pe = dynamic_cast<aris::dynamic::MatrixVariable*>(model()->findVariable("tool0_pe"))) {
			std::copy_n(tool0_pe->data().data(), 6, imp_->seven_axis_param.tool0_pe);
		}
		if (auto tool0_pe_type = dynamic_cast<aris::dynamic::StringVariable*>(model()->findVariable("tool0_pe_type"))) {
			imp_->seven_axis_param.tool0_pe_type = tool0_pe_type->data();
		}
		if (auto base_pe = dynamic_cast<aris::dynamic::MatrixVariable*>(model()->findVariable("base_pe"))) {
			std::copy_n(base_pe->data().data(), 6, imp_->seven_axis_param.base2ref_pe);
		}
		if (auto base_pe_type = dynamic_cast<aris::dynamic::StringVariable*>(model()->findVariable("base_pe_type"))) {
			imp_->seven_axis_param.base2ref_pe_type = base_pe_type->data();
		}
	}

	auto SevenAxisInverseKinematicSolver5::kinPos()->int{
		double output_pos[17], input_pos[7], current_input_pos[7];
		model()->getOutputPos(output_pos);
		model()->getInputPos(current_input_pos);

		if (auto ret = kinPosPure(output_pos, input_pos, whichRoot()))
			return ret;

		// 设置所有杆件位置 //
		for (aris::Size i = 0; i < 7; ++i) {
			if (&imp_->joints[i]->makI()->fatherPart() == imp_->parts[i + 1]) {
				double pm_prt_i[16], pm_mak_i[16], pm_rot[16];
				double pe[6]{ 0, 0, 0, 0, 0, input_pos[i] };
				s_pe2pm(pe, pm_rot);
				s_pm_dot_pm(*imp_->joints[i]->makJ()->pm(), pm_rot, pm_mak_i);
				s_pm_dot_inv_pm(pm_mak_i, *imp_->joints[i]->makI()->prtPm(), pm_prt_i);
				imp_->parts[i + 1]->setPm(pm_prt_i);
			}
			else {
				double pm_prt_j[16], pm_mak_j[16], pm_rot[16];
				double pe[6]{ 0, 0, 0, 0, 0, -input_pos[i] };
				s_pe2pm(pe, pm_rot);
				s_pm_dot_pm(*imp_->joints[i]->makI()->pm(), pm_rot, pm_mak_j);
				s_pm_dot_inv_pm(pm_mak_j, *imp_->joints[i]->makJ()->prtPm(), pm_prt_j);
				imp_->parts[i + 1]->setPm(pm_prt_j);
			}
		}

		// 设置电机位置 //
		for (aris::Size i = 0; i < 7; ++i) {
			imp_->motions[i]->setMpInternal(input_pos[i]);
		}

		return 0;
	}
	auto SevenAxisInverseKinematicSolver5::kinPosPure(const double* output, double* input, std::int64_t which_root, const double* current_input)const->int {
		double ee_pos[17]{}, root_mem[7]{};

		s_pos2pm(imp_->EE->posType(), output, ee_pos);
		ee_pos[16] = output[s_pos_type_size(imp_->EE->posType())];

		constexpr double input_period[7]{
			aris::PI * 2, aris::PI * 2,aris::PI * 2,aris::PI * 2,aris::PI * 2,aris::PI * 2,aris::PI * 2,
		};

		if (current_input == nullptr) {
			double current_input_pos[7];
			for (int i = 0; i < 7; ++i)
				current_input_pos[i] = model()->motionPool()[i].mpInternal();
			return s_ik(7, rootNumber(), &imp_->seven_axis_param, sevenAxisInverse5Q5, which_root, ee_pos, input, root_mem, input_period, current_input_pos);
		}
		else {
			return s_ik(7, rootNumber(), &imp_->seven_axis_param, sevenAxisInverse5Q5, which_root, ee_pos, input, root_mem, input_period, current_input);
		}
	}
	SevenAxisInverseKinematicSolver5::~SevenAxisInverseKinematicSolver5() = default;
	SevenAxisInverseKinematicSolver5::SevenAxisInverseKinematicSolver5() :InverseKinematicSolver(1, 0.0), imp_(new Imp) {
		setWhichRoot(8);
		setRootNumber(8);
	}
	ARIS_DEFINE_BIG_FOUR_CPP(SevenAxisInverseKinematicSolver5);

	ARIS_REGISTRATION{
		aris::core::class_<SevenAxisInverseKinematicSolver5>("SevenAxisInverseKinematicSolver5")
			.inherit<InverseKinematicSolver>()
			;
	}
}
