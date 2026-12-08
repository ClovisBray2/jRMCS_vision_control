#include <rclcpp/node.hpp>             // 提供 ROS 2 的 Node 基类，本文件通过它读取节点参数。
#include <rmcs_executor/component.hpp> // 提供 Component 基类及输入、输出接口模板。
#include <rmcs_msgs/keyboard.hpp>      // 提供表示键盘状态的 Keyboard 类型。
#include <rmcs_msgs/mouse.hpp>         // 提供表示鼠标状态的 Mouse 类型。
#include <rmcs_msgs/shoot_mode.hpp>    // 提供 ShootMode 枚举，供模式变量和输出接口使用。
#include <rmcs_msgs/switch.hpp>        // 提供表示遥控器拨杆位置的 Switch 枚举。

// C++17 可以用 `::` 在一行里声明多层嵌套的命名空间。
namespace rmcs_core::controller::shooting {

// 类名后的冒号引出基类列表。这里用 `public` 继承了两个基类。
class BulletFeederController17mm
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    // 构造函数与类同名。冒号后的 `Node(...)` 在进入函数体之前初始化 Node 基类。
    BulletFeederController17mm()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {

        // `get_parameter(...)` 返回参数对象，随后用 `.` 调用该对象的 `as_double()`。
        double bullets_per_feeder_turn = get_parameter("bullets_per_feeder_turn").as_double();
        double bullet_feeder_angle_per_bullet = 2 * std::numbers::pi / bullets_per_feeder_turn;

        double shot_frequency = get_parameter("shot_frequency").as_double();
        bullet_feeder_working_velocity = bullet_feeder_angle_per_bullet * shot_frequency;
        double safe_shot_frequency = get_parameter("safe_shot_frequency").as_double();
        bullet_feeder_safe_shot_velocity = bullet_feeder_angle_per_bullet * safe_shot_frequency;

        double eject_frequency = get_parameter("eject_frequency").as_double();
        bullet_feeder_eject_velocity_ = -bullet_feeder_angle_per_bullet * eject_frequency;
        bullet_feeder_eject_time_ =
            static_cast<int>(std::round(1000.0 * get_parameter("eject_time").as_double()));

        double deep_eject_frequency = get_parameter("deep_eject_frequency").as_double();
        bullet_feeder_deep_eject_velocity_ = -bullet_feeder_angle_per_bullet * deep_eject_frequency;
        bullet_feeder_deep_eject_time_ =
            static_cast<int>(std::round(1000.0 * get_parameter("deep_eject_time").as_double()));

        single_shot_max_stop_delay_ = static_cast<int>(
            std::round(1000.0 * get_parameter("single_shot_max_stop_delay").as_double()));

        bullet_allowance_default_ =
            get_parameter_or("bullet_allowance_default", static_cast<std::int64_t>(100));

        register_input("/gimbal/friction_ready", friction_ready_);
        register_input("/gimbal/bullet_fired", bullet_fired_);
        register_input(
            "/gimbal/control_bullet_allowance/limited_by_heat",
            control_bullet_allowance_limited_by_heat_, false);

        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/mouse", mouse_);
        register_input("/remote/keyboard", keyboard_);

        register_input("/auto_aim/should_shoot", should_shoot_, false);
        register_input("/auto_aim/single_shoot", single_shoot_, false);

        register_input("/gimbal/bullet_feeder/velocity", bullet_feeder_velocity_);
        register_output(
            "/gimbal/bullet_feeder/control_velocity", bullet_feeder_control_velocity_, nan_);

        register_output("/gimbal/shooter/mode", shoot_mode_, rmcs_msgs::ShootMode::AUTOMATIC);
    }

    // `override` 让编译器检查这里是否正确重写了基类的虚函数。
    void before_updating() override {
        if (!should_shoot_.ready())
            should_shoot_.bind_directly(false);
        if (!single_shoot_.ready())
            single_shoot_.bind_directly(false);
        if (!control_bullet_allowance_limited_by_heat_.ready()) {
            // 相邻的字符串字面量会合并成一个字符串。`static_cast<long>` 显式转换类型，
            // 让最后一个参数与日志格式里的 `%ld` 相匹配。
            RCLCPP_WARN(
                get_logger(),
                "Failed to fetch \"/gimbal/control_bullet_allowance/limited_by_heat\", using the "
                "fixed %ld.",
                static_cast<long>(bullet_allowance_default_));
            control_bullet_allowance_limited_by_heat_.make_and_bind_directly(
                bullet_allowance_default_);
        }
    }

    void update() override {
        // 此处的 `*` 调用接口重载的 `operator*()`。`auto&` 让局部名字绑定到返回的引用，
        // 所以通过这个名字赋值会修改接口里的原值。
        auto& shoot_mode = *shoot_mode_;

        // 这里的 `const auto` 按值初始化局部变量，得到的副本不能重新赋值。
        const auto switch_right = *switch_right_;
        const auto switch_left = *switch_left_;
        const auto mouse = *mouse_;
        const auto keyboard = *keyboard_;

        // 在下方的函数体中，`Switch` 等名字可以省略前缀 `rmcs_msgs::`。
        using namespace rmcs_msgs;
        const bool current_should_shoot = *should_shoot_;

        // `||` 表示“或”，`&&` 表示“且”。左边足以决定结果时，右边不会求值。
        if ((switch_left == Switch::UNKNOWN || switch_right == Switch::UNKNOWN)
            || (switch_left == Switch::DOWN && switch_right == Switch::DOWN)) {
            reset_all_controls();
        } else {
            std::int64_t bullet_allowance = 0;

            if (switch_right != Switch::DOWN) {
                // @NOTE: Single shoot is only for rune mode, so remove manual switch
                //  shoot_mode = keyboard.f ? ShootMode::SINGLE : ShootMode::AUTOMATIC;
                shoot_mode = ShootMode::AUTOMATIC;

                single_shot_stop_counter_ = std::max(0, single_shot_stop_counter_ - 1);
                temporary_single_shot_counter_ = std::max(0, temporary_single_shot_counter_ - 1);

                const auto current_single_shoot = *single_shoot_;

                /*  */ if (!last_mouse_.left && mouse.left) { // NOLINT
                    single_shot_stop_counter_ = single_shot_max_stop_delay_;
                } else if (last_switch_left_ != Switch::DOWN && switch_left == Switch::DOWN) {
                    single_shot_stop_counter_ = single_shot_max_stop_delay_;
                    temporary_single_shot_counter_ = 500;
                } else if (current_single_shoot && current_should_shoot && !last_should_shoot_) {
                    single_shot_stop_counter_ = single_shot_max_stop_delay_;
                }

                // 三元运算符 `条件 ? 值1 : 值2` 在条件为真时取值1，为假时取值2。
                shoot_mode = temporary_single_shot_counter_ > 0 ? ShootMode::SINGLE : shoot_mode;
                if (current_single_shoot)
                    shoot_mode = ShootMode::SINGLE;

                if (*bullet_fired_)
                    single_shot_stop_counter_ = 0;

                if (*friction_ready_) {
                    if (shoot_mode == ShootMode::AUTOMATIC) {
                        // `->` 通过接口访问其值的成员，例如 `mouse_->right` 等价于
                        // `(*mouse_).right`。
                        auto aiming_enable = mouse_->right || (switch_right == Switch::UP);
                        auto attack_intent = mouse_->left || (switch_left == Switch::DOWN);
                        auto triggered = aiming_enable ? *should_shoot_ : attack_intent;
                        bullet_allowance =
                            triggered ? *control_bullet_allowance_limited_by_heat_ : 0;
                    } else {
                        auto triggered = single_shot_stop_counter_ > 0;
                        bullet_allowance =
                            triggered && (*control_bullet_allowance_limited_by_heat_ > 0);
                    }
                }
            }

            update_bullet_feeder_velocity(bullet_allowance);
        }

        last_switch_right_ = switch_right;
        last_switch_left_ = switch_left;
        last_mouse_ = mouse;
        last_keyboard_ = keyboard;
        last_should_shoot_ = current_should_shoot;
    }

    // `private:` 后面的成员可以由本类和它的友元直接访问。
private:
    void reset_all_controls() {
        *shoot_mode_ = rmcs_msgs::ShootMode::AUTOMATIC;

        *bullet_feeder_control_velocity_ = nan_;
    }

    void update_bullet_feeder_velocity(int64_t bullet_allowance) {
        if (bullet_allowance <= 0) {
            bullet_feeder_working_status_ = 0;
            *bullet_feeder_control_velocity_ = 0.0;
            return;
        }

        update_jam_detection();

        if (bullet_feeder_cool_down_ > 0) {
            bullet_feeder_cool_down_--;
            return;
        }

        double new_control_velocity = bullet_allowance > 1 ? bullet_feeder_working_velocity
                                                           : bullet_feeder_safe_shot_velocity;
        if (new_control_velocity > *bullet_feeder_control_velocity_)
            bullet_feeder_working_status_ = std::min(0, bullet_feeder_working_status_);
        *bullet_feeder_control_velocity_ = new_control_velocity;
    }

    void update_jam_detection() {
        auto control_velocity = *bullet_feeder_control_velocity_;
        if (control_velocity > 0.0) {
            auto velocity = *bullet_feeder_velocity_;
            if (velocity > control_velocity / 2) {
                if (bullet_feeder_working_status_ < 0) {
                    bullet_feeder_working_status_ = 0;
                } else if (bullet_feeder_working_status_ < 500) {
                    bullet_feeder_working_status_++;
                } else {
                    bullet_feeder_jammed_count_ = 0;
                }
            } else {
                if (bullet_feeder_working_status_ == 500) {
                    enter_jam_protection();
                    RCLCPP_INFO(
                        get_logger(), "Instant jammed! Count = %d", bullet_feeder_jammed_count_);
                } else if (bullet_feeder_working_status_ > 0) {
                    bullet_feeder_working_status_ = 0;
                } else if (bullet_feeder_working_status_ > -500) {
                    bullet_feeder_working_status_--;
                } else {
                    enter_jam_protection();
                    RCLCPP_INFO(get_logger(), "Jammed! Count = %d", bullet_feeder_jammed_count_);
                }
            }
        }
    }

    void enter_jam_protection() {
        bullet_feeder_working_status_ = 0;
        if (++bullet_feeder_jammed_count_ <= 2) {
            *bullet_feeder_control_velocity_ = bullet_feeder_eject_velocity_;
            bullet_feeder_cool_down_ = bullet_feeder_eject_time_;
        } else {
            *bullet_feeder_control_velocity_ = bullet_feeder_deep_eject_velocity_;
            bullet_feeder_cool_down_ = bullet_feeder_deep_eject_time_;
        }
    }

    // `static` 表示成员属于类，所有实例共用一份。`constexpr` 允许它用于常量表达式。
    // `quiet_NaN()` 返回 `double` 类型的 NaN，也就是浮点数中的“非数值”。
    static constexpr double nan_ = std::numeric_limits<double>::quiet_NaN();

    double bullet_feeder_working_velocity, bullet_feeder_safe_shot_velocity;
    double bullet_feeder_eject_velocity_, bullet_feeder_deep_eject_velocity_;
    int bullet_feeder_eject_time_, bullet_feeder_deep_eject_time_;

    int single_shot_max_stop_delay_, single_shot_stop_counter_ = 0;

    std::int64_t bullet_allowance_default_ = 100;

    // `InputInterface<T>` 和 `OutputInterface<T>` 是类模板，尖括号内指定接口值的类型。
    InputInterface<bool> friction_ready_;
    InputInterface<bool> bullet_fired_;
    InputInterface<int64_t> control_bullet_allowance_limited_by_heat_;

    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Mouse> mouse_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;

    InputInterface<bool> should_shoot_;
    InputInterface<bool> single_shoot_;
    bool last_should_shoot_ = false;

    rmcs_msgs::Switch last_switch_right_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Switch last_switch_left_ = rmcs_msgs::Switch::UNKNOWN;
    rmcs_msgs::Mouse last_mouse_ = rmcs_msgs::Mouse::zero();
    rmcs_msgs::Keyboard last_keyboard_ = rmcs_msgs::Keyboard::zero();

    InputInterface<double> bullet_feeder_velocity_;
    int bullet_feeder_working_status_ = 0;
    int bullet_feeder_jammed_count_ = 0;
    int bullet_feeder_cool_down_ = 0;

    int temporary_single_shot_counter_ = 0;
    OutputInterface<rmcs_msgs::ShootMode> shoot_mode_;

    OutputInterface<double> bullet_feeder_control_velocity_;
};

} // namespace rmcs_core::controller::shooting

#include <pluginlib/class_list_macros.hpp> // 提供下方的 PLUGINLIB_EXPORT_CLASS 插件导出宏。

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::shooting::BulletFeederController17mm, rmcs_executor::Component)
