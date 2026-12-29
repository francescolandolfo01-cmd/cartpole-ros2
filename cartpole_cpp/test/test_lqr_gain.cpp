#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "control_core/cart_pole.h"
#include "control_core/dlqr.h"
#include "control_core/state_space.h"

TEST(LqrGain, MatchesReference)
{
    // A, B da cartPoleLinearUpright con CartPoleParams di default
    Eigen::Matrix<double, 4, 4> A = Eigen::Matrix<double, 4, 4>::Zero();
    Eigen::Matrix<double, 4, 1> B = Eigen::Matrix<double, 4, 1>::Zero();
    control_core::CartPoleParams p{};
    control_core::cartPoleLinearUpright(p, A, B);
    // StateSpace<4, 1>: Ts = 0.002, x0 = zero
    control_core::StateSpace<4, 1> sys (A, B, 0.002, Eigen::Matrix<double, 4, 1>::Zero());
    // Q = diag(1, 1, 10, 1), R = 0.1, maxIter e tol come in lqr_controller.cpp
    Eigen::Matrix<double, 4, 4> Q = Eigen::Matrix<double, 4, 4>::Zero();
    Q(0,0) = 1;
    Q(1,1) = 1;
    Q(2,2) = 10;
    Q(3,3) = 1;
    Eigen::Matrix<double, 1, 1> R = Eigen::Matrix<double, 1, 1>::Zero();
    R << 0.1;
    int maxIter = 10000;
    double tol = 1e-9;
    Eigen::Matrix<double, 4, 4> P{ Eigen::Matrix<double, 4, 4>::Zero() };
    Eigen::Matrix<double, 1, 4> K{ Eigen::Matrix<double, 1, 4>::Zero() };
    // EXPECT_TRUE sul valore restituito da dlqr<4, 1>
    bool ok = control_core::dlqr<4, 1>(sys.Ad(), sys.Bd(), Q, R, maxIter, tol, P, K);
    EXPECT_TRUE(ok);
    // EXPECT_NEAR su ogni K(0, j), tolleranza 1e-4
    EXPECT_NEAR(K(0, 0), -3.1149, 1e-4);
    EXPECT_NEAR(K(0, 1), -5.6376, 1e-4);
    EXPECT_NEAR(K(0, 2), -45.5594, 1e-4);
    EXPECT_NEAR(K(0, 3), -10.2964, 1e-4);
}

TEST(LqrGain, ClosedLoopStable)
{
    // stesso K; raggio spettrale di Ad - Bd * K < 1
    // in Eigen: M.eigenvalues() restituisce un vettore complesso; poi .cwiseAbs().maxCoeff()
    Eigen::Matrix<double, 4, 4> A = Eigen::Matrix<double, 4, 4>::Zero();
    Eigen::Matrix<double, 4, 1> B = Eigen::Matrix<double, 4, 1>::Zero();
    control_core::CartPoleParams p{};
    control_core::cartPoleLinearUpright(p, A, B);
    // StateSpace<4, 1>: Ts = 0.002, x0 = zero
    control_core::StateSpace<4, 1> sys (A, B, 0.002, Eigen::Matrix<double, 4, 1>::Zero());
    // Q = diag(1, 1, 10, 1), R = 0.1, maxIter e tol come in lqr_controller.cpp
    Eigen::Matrix<double, 4, 4> Q = Eigen::Matrix<double, 4, 4>::Zero();
    Q(0,0) = 1;
    Q(1,1) = 1;
    Q(2,2) = 10;
    Q(3,3) = 1;
    Eigen::Matrix<double, 1, 1> R = Eigen::Matrix<double, 1, 1>::Zero();
    R << 0.1;
    int maxIter = 10000;
    double tol = 1e-9;
    Eigen::Matrix<double, 4, 4> P{ Eigen::Matrix<double, 4, 4>::Zero() };
    Eigen::Matrix<double, 1, 4> K{ Eigen::Matrix<double, 1, 4>::Zero() };
    bool ok = control_core::dlqr<4, 1>(sys.Ad(), sys.Bd(), Q, R, maxIter, tol, P, K);
    EXPECT_TRUE(ok);
    double rho = (sys.Ad() - sys.Bd()*K).eigenvalues().cwiseAbs().maxCoeff();
    EXPECT_LT(rho, 1.0);
}
