#include <memory>
#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "cartpole_interfaces/msg/cart_pole_state.hpp"
#include "control_core/cart_pole.h"
#include "control_core/state_space.h"
#include "control_core/dlqr.h"

class LqrController : public rclcpp::Node
{
public:
    LqrController() : Node("lqr_controller")
    {
        // 1. A (4×4), B (4×1) → cartPoleLinearUpright(m_p, A, B)
        Eigen::Matrix<double, 4, 4> A =  Eigen::Matrix<double, 4, 4>::Zero();
        Eigen::Matrix<double, 4, 1> B =  Eigen::Matrix<double, 4, 1>::Zero();
        control_core::cartPoleLinearUpright(m_p, A, B);
        // 2. StateSpace<4, 1> con Ts = 0.002 e x0 = Zero() → Ad(), Bd()
        control_core::StateSpace<4, 1> sys(A, B, 0.002, Eigen::Matrix<double, 4, 1>::Zero());
        Eigen::Matrix<double, 4, 4> Ad{ sys.Ad() };
        Eigen::Matrix<double, 4, 1> Bd{ sys.Bd() };
        // 3. Q = diag(1, 1, 10, 1) (Zero() + 4 elementi), R (1×1) = 0.1
        Eigen::Matrix<double, 4, 4> Q =  Eigen::Matrix<double, 4, 4>::Zero();
        Q << 1, 0, 0, 0,
             0, 1, 0, 0,
             0, 0, 10, 0,
             0, 0, 0, 1;
        Eigen::Matrix<double, 1, 1> R{};
        R << 0.1;
        // 4. P (4×4); dlqr(…, 10000, 1e-9, P, m_K); se false → RCLCPP_ERROR
        Eigen::Matrix<double, 4, 4> P =  Eigen::Matrix<double, 4, 4>::Zero();
        bool ok{control_core::dlqr<4, 1> (Ad, Bd, Q, R, 10000, 1e-9, P, m_K)};
        if(!ok)
            RCLCPP_ERROR(get_logger(), "dlqr non converge");
        // 5. RCLCPP_INFO: "K = [%.4f, %.4f, %.4f, %.4f]" con m_K(0, 0) … m_K(0, 3)
        RCLCPP_INFO(get_logger(), "K = [%.4f, %.4f, %.4f, %.4f]", m_K(0, 0), m_K(0, 1), m_K(0, 2), m_K(0, 3));
        // 6. subscription CartPoleState su "/cart_pole/state" → onState
        m_stateSub = create_subscription<cartpole_interfaces::msg::CartPoleState>("/cart_pole/state", rclcpp::SensorDataQoS(), [this](const cartpole_interfaces::msg::CartPoleState::SharedPtr msg) { onState(msg); });
        //    publisher Float64 su "/cart_pole/force"; entrambi SensorDataQoS
        m_forcePub = create_publisher<std_msgs::msg::Float64>("/cart_pole/force", rclcpp::SensorDataQoS());
    }

private:
    void onState(const cartpole_interfaces::msg::CartPoleState::SharedPtr msg)
    {
        // 1. x (4×1) dai 4 campi del messaggio
        Eigen::Matrix<double, 4, 1> x = Eigen::Matrix<double, 4, 1>::Zero();
        x << msg->x, msg->x_dot, msg->theta, msg->theta_dot;
        // 2. u = −(m_K * x)(0)
        double u = -(m_K * x)(0);
        // 3. Float64 con data = u → publish
        auto mex = std_msgs::msg::Float64();
        mex.data = u;
        m_forcePub->publish(mex);
    }

    control_core::CartPoleParams m_p{};
    Eigen::Matrix<double, 1, 4> m_K{};
    rclcpp::Subscription<cartpole_interfaces::msg::CartPoleState>::SharedPtr m_stateSub{};
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr m_forcePub{};
    // membri: subscription, publisher
};

// main
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LqrController>());
    rclcpp::shutdown();
    return 0;
}
