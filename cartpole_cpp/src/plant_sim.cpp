#include <memory>
#include <chrono>

#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "cartpole_interfaces/msg/cart_pole_state.hpp"
#include "control_core/cart_pole.h"
#include "control_core/rk4.h"


constexpr double kTs{ 0.002 };

class PlantSim : public rclcpp::Node
{
public:
    PlantSim() : Node("plant_sim")
    {
        // 1. parametro double "theta0" (default 0.1); m_x = (0, 0, theta0, 0)
        declare_parameter("theta0", 0.1);
        double theta0{ get_parameter("theta0").as_double() };
        m_x(2) = theta0;
        // 2. publisher CartPoleState su "/cart_pole/state" con SensorDataQoS
        m_statePub = create_publisher<cartpole_interfaces::msg::CartPoleState>("/cart_pole/state", rclcpp::SensorDataQoS());
        // 3. subscription Float64 su "/cart_pole/force" con SensorDataQoS -> onForce
        m_forceSub = create_subscription<std_msgs::msg::Float64>("/cart_pole/force", rclcpp::SensorDataQoS(), [this](const std_msgs::msg::Float64::SharedPtr msg) { onForce(msg); });
        // 4. timer a 2 ms -> onTimer
        m_timer = create_wall_timer(std::chrono::milliseconds(2), [this]() { onTimer(); });
    }

private:
    void onForce(const std_msgs::msg::Float64::SharedPtr msg)
    {
        // m_u(0) = forza ricevuta
        m_u(0) = msg->data;
    }

    void onTimer()
    {
        // 1. f = lambda [this](x, u) che restituisce control_core::cartPoleDynamics(x, u, m_p)
        auto f = [this](const Eigen::Matrix<double, 4, 1>& x, const Eigen::Matrix<double, 1, 1>& u) {return control_core::cartPoleDynamics(x, u, m_p);};
        // 2. m_x = rk4Step<4, 1>(f, m_x, m_u, kTs)
        m_x = control_core::rk4Step<4, 1>(f, m_x, m_u, kTs);
        // 3. riempi un CartPoleState con m_x e pubblicalo
        auto message = cartpole_interfaces::msg::CartPoleState();
        message.x = m_x[0];
        message.x_dot = m_x[1];
        message.theta = m_x[2];
        message.theta_dot = m_x[3];
        m_statePub->publish(message);
    }

    control_core::CartPoleParams m_p{};
    Eigen::Matrix<double, 4, 1> m_x{ Eigen::Matrix<double, 4, 1>::Zero() };
    Eigen::Matrix<double, 1, 1> m_u{ Eigen::Matrix<double, 1, 1>::Zero() };
    // publisher, subscription, timer: tipi come in state_monitor_cpp
    rclcpp::Publisher<cartpole_interfaces::msg::CartPoleState>::SharedPtr m_statePub{};
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr m_forceSub{};
    rclcpp::TimerBase::SharedPtr m_timer{};
};

// main: init, make_shared, spin con SingleThreadedExecutor (rclcpp::spin va bene), shutdown
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlantSim>());
    rclcpp::shutdown();
    return 0;
}
