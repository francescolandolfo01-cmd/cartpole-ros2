#include <cmath>
#include <memory>

#include "cartpole_interfaces/msg/cart_pole_state.hpp"
#include "cartpole_interfaces/srv/get_max_angle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

using CartPoleState = cartpole_interfaces::msg::CartPoleState;
using GetMaxAngle = cartpole_interfaces::srv::GetMaxAngle;

constexpr double kRadToDeg{ 180.0 / 3.14159265358979323846 };

class StateMonitor : public rclcpp::Node
{
public:
    StateMonitor()
        : Node("state_monitor_cpp")
    {
        // m_sub: create_subscription<CartPoleState>, coda 10, lambda [this] che chiama onState
        m_sub = this->create_subscription<CartPoleState>("/cart_pole/state", 10,
                [this](const CartPoleState& msg) { onState(msg); });
        // m_pub: create_publisher<std_msgs::msg::Float64>, coda 10
        m_pub = this->create_publisher<std_msgs::msg::Float64>("/cart_pole/theta_deg", 10);
        // m_srv: create_service<GetMaxAngle>("~/get_max_angle", lambda [this] che chiama onGetMax)
        m_srv = create_service<GetMaxAngle>(
            "~/get_max_angle",
        [this](const std::shared_ptr<GetMaxAngle::Request> request,
                   std::shared_ptr<GetMaxAngle::Response> response)
            { onGetMax(request, response); });
    }

private:
    void onState(const CartPoleState& msg)
    {
        // gradi, aggiorna m_maxDeg (con |θ|) e m_samples, pubblica Float64 (campo .data)
        double deg {msg.theta*kRadToDeg};
        if(std::abs(deg) > m_maxDeg) {
            m_maxDeg = std::abs(deg);
        }
        ++m_samples;
        std_msgs::msg::Float64 out{};
        out.data = deg;
        m_pub->publish(out);
    }

    void onGetMax(const std::shared_ptr<GetMaxAngle::Request>,
                  std::shared_ptr<GetMaxAngle::Response> response)
    {
        // riempi response, log con RCLCPP_INFO, azzera i due membri
        response->max_theta_deg = m_maxDeg;
        response->samples = m_samples;
        RCLCPP_INFO(get_logger(), "max %.2f deg, %u samples", m_maxDeg, m_samples);
        m_maxDeg = 0.0;
        m_samples = 0;
    }

    rclcpp::Subscription<CartPoleState>::SharedPtr m_sub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr m_pub;
    rclcpp::Service<GetMaxAngle>::SharedPtr m_srv;
    double m_maxDeg{ 0.0 };
    unsigned int m_samples{ 0 };
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StateMonitor>());
    rclcpp::shutdown();
    return 0;
}
