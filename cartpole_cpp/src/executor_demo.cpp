#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

class ExecutorDemo : public rclcpp::Node
{
public:
    ExecutorDemo() : Node("executor_demo")
    {
        // 1. parametri bool "multi" e "separate_group", entrambi false
        declare_parameter<bool>("multi", false);
        declare_parameter<bool>("separate_group", false);
        // 2. se separate_group è true: m_srv_group = nuovo gruppo MutuallyExclusive
        if(get_parameter("separate_group").as_bool()) {
            m_srv_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        }
        // 3. timer a 10 ms -> onTimer, gruppo di default
        m_timer = create_wall_timer(std::chrono::milliseconds(10), [this]() { onTimer(); }, nullptr);
        // 4. servizio "~/slow" di tipo std_srvs::srv::Trigger -> onSlow, nel gruppo m_srv_group
        m_srv = create_service<std_srvs::srv::Trigger>("~/slow", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
           std::shared_ptr<std_srvs::srv::Trigger::Response> res) { onSlow(req, res); }, rclcpp::ServicesQoS(), m_srv_group);
        m_last = std::chrono::steady_clock::now();
    }

private:

    void onTimer()
    {
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double, std::milli>(now - m_last).count();
    m_last = now;
    ++m_ticks;
    if (dt > 15.0) {
        RCLCPP_WARN(get_logger(), "gap: %.1f ms", dt);
    }
}
    // onSlow: firma di una callback Trigger (come onGetMax del 7/12)
    void onSlow(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
            std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
    // 1. dormi 200 ms
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    // 2. res->success = …
    res->success = true;
    // 3. res->message = "ticks = " + …
    res->message = "ticks = " + std::to_string(m_ticks);
    }
    // dorme 200 ms, poi success = true e message = "ticks = " + valore di m_ticks

    rclcpp::CallbackGroup::SharedPtr m_srv_group{ nullptr };
    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_srv;
    std::chrono::steady_clock::time_point m_last;
    std::atomic<int> m_ticks{ 0 };
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ExecutorDemo>();
    // leggi "multi" dal nodo; if/else con SingleThreadedExecutor o MultiThreadedExecutor
    if (node->get_parameter("multi").as_bool()) {
    rclcpp::executors::MultiThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
    } else {
    // stesse tre righe con SingleThreadedExecutor
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    exec.spin();
    }
    rclcpp::shutdown();
    return 0;
}
