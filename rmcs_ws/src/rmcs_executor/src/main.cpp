#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <execinfo.h>
#include <unistd.h>

#include <regex>

#include <pluginlib/class_loader.hpp>
#include <rclcpp/executors.hpp>

#include "executor.hpp"
#include "rmcs_executor/component.hpp"

void segmentation_fault_handler(int) {
    void* array[100];

    int size = backtrace(array, 100);
    fprintf(stderr, "[Fatal] Segmentation fault\n>>> STACK TRACE BEGIN\n");

    // Print the stack trace to stderr.
    if (size >= 2)
        // Remove the stack trace used to call this function.
        backtrace_symbols_fd(array + 2, size - 2, STDERR_FILENO);
    else
        backtrace_symbols_fd(array, size, STDERR_FILENO);

    fprintf(stderr, "<<< STACK TRACE END\n");

    exit(1);
}

int main(int argc, char** argv) {
    std::signal(SIGSEGV, segmentation_fault_handler);
    //把 ROS 2 的“运行环境”启动起来
    rclcpp::init(argc, argv);

    //建立插件表
    //"rmcs_executor"为ROS 包名 ，去它的资源目录找`plugins.xml`
    //"rmcs_executor::Component"基类全名 ，只认继承这个基类的类
    //创建了一个对象`component_loader` 
    //`component_loader` 读取的是 人手写的 xml 文本 ，并建立一张“字符串 → 哪个`.so` ”的目录
    pluginlib::ClassLoader<rmcs_executor::Component> component_loader(
        "rmcs_executor", "rmcs_executor::Component");

    //先创建一个名字叫`rmcs_executor` 的执行器对象进入官方执行器rcl_executor中；
    //然后把它登记进 ROS 官方执行器，让`spin()` 能驱动它，从而具备 ROS 节点的能力（参数、`ros2 node list` 、日志等）
    rclcpp::executors::SingleThreadedExecutor rcl_executor;
    auto executor = std::make_shared<rmcs_executor::Executor>("rmcs_executor", rcl_executor);
    rcl_executor.add_node(executor);

    //从节点参数读出来填入这个容器
    std::vector<std::string> component_descriptions;
    executor->get_parameter("components", component_descriptions);

    std::regex regex(R"(\s*(\S+)\s*->\s*(\S+)\s*)");
    //`\s` 一个空白字符（空格、tab 都算)   ######   `\S` 一个 非 空白字符（字母、`:` 、`_` 都算） 
    //`*` 前面的东西出现 0 次或多次   ######   `+` 前面的东西出现 1 次或多次 
    //`(...)` 捕获组 ：把匹配到的内容单独存起来，后面能取出来 `->` 字面意思，就是匹配这两个字符

    for (const auto& component_description : component_descriptions) {
        //`std::smatch` 对象，装匹配结果
        std::smatch matches;
        std::string plugin_name, component_name;

        //`regex_match` 整串从头到尾 必须完全 符合规则
        //`regex_search` 串里 任意一段 符合就行
        if (std::regex_search(component_description, matches, regex)) {
            if (matches.size() != 3)
                throw std::runtime_error("In regex matching: unexpected number of matches");
            plugin_name = matches[1].str();
            component_name = matches[2].str();
        } else {
            plugin_name = component_name = component_description;
        }

        //component.hpp 第 448-449 行处用到
        rmcs_executor::Component::initializing_component_name = component_name;
        //用字符串作为类名去查表，查到工厂后创建一个空壳对象，把对象的指针返回给你。
        auto component = component_loader.createSharedInstance(plugin_name);
        executor->add_component(component);
    }

    executor->start();
    rcl_executor.spin();

    rclcpp::shutdown();
}
