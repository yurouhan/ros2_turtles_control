#include "nlohmann/json.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <fstream>
#include <filesystem>
#include "rclcpp/rclcpp.hpp"
#include "turtlesim/srv/spawn.hpp"
#include "turtlesim/srv/teleport_absolute.hpp"
#include "turtlesim/srv/kill.hpp"
#include <vector>
#include <string>
#include <random>
#include <chrono>
#include <cmath>
#include <map>
#include <algorithm>
#include <iostream>
#include <unordered_set>
#include <thread>

using json = nlohmann::json;

struct Point {
    float x;
    float y;
    Point(float x_, float y_) : x(x_), y(y_) {}

    // 带误差的点对比
    bool operator==(const Point& other) const {
        return std::fabs(x - other.x) < 0.01f && std::fabs(y - other.y) < 0.01f;
    }

    // 计算与另一个点的距离平方
    float distance_sq(const Point& other) const {
        float dx = x - other.x;
        float dy = y - other.y;
        return dx*dx + dy*dy;
    }
};

class NumberTurtleController : public rclcpp::Node
{
public:
    NumberTurtleController() : Node("number_turtle_controller"),
                               random_gen_(std::random_device()()), // 初始化随机数生成器
                               xy_dist_(0.5f, 10.5f) // 初始化坐标分布（0.5-10.5）
    {
        // 1. 加载数字配置
        if (!load_number_configs()) {
            RCLCPP_FATAL(this->get_logger(), "加载数字配置文件失败！");
            rclcpp::shutdown();
            return;
        }

        // 2. 创建服务客户端
        spawn_client_ = this->create_client<turtlesim::srv::Spawn>("/spawn");
        kill_client_ = this->create_client<turtlesim::srv::Kill>("/kill");

        // 3. 等待服务端就绪
        if (!spawn_client_->wait_for_service(std::chrono::seconds(3)) ||
            !kill_client_->wait_for_service(std::chrono::seconds(3))) {
            RCLCPP_FATAL(this->get_logger(), "未检测到turtlesim运行，请先启动turtlesim_node！");
            rclcpp::shutdown();
            return;
        }

        // 4. 初始清理：删除默认海龟turtle1
        kill_default_turtle();

        RCLCPP_INFO(this->get_logger(), "=== 数字海龟绘制控制器已启动 ===");
        RCLCPP_INFO(this->get_logger(), "输入 0-9 绘制对应数字，输入 q 退出");

        // 5. 启动交互式循环
        run_interactive_loop();
    }

private:
    std::map<int, std::pair<size_t, std::vector<Point>>> number_configs_;
    // 记录当前创建的海龟名称
    std::vector<std::string> current_turtles_;

    // ROS2服务客户端
    rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr spawn_client_;
    rclcpp::Client<turtlesim::srv::Kill>::SharedPtr kill_client_;

    // 全局随机数生成器和分布
    std::mt19937 random_gen_;
    std::uniform_real_distribution<float> xy_dist_;

    // 删除默认海龟turtle1
    void kill_default_turtle()
    {
        auto req = std::make_shared<turtlesim::srv::Kill::Request>();
        req->name = "turtle1";
        kill_client_->async_send_request(req);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

   
    // 删除所有自定义创建的海龟
    void kill_all_our_turtles()
    {
        if (current_turtles_.empty()) return;

        for (const auto& name : current_turtles_) {
            auto req = std::make_shared<turtlesim::srv::Kill::Request>();
            req->name = name;
            auto future = kill_client_->async_send_request(req);
            rclcpp::spin_until_future_complete(this->get_node_base_interface(), future);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        current_turtles_.clear();
        RCLCPP_INFO(this->get_logger(), "已删除所有海龟 → 轨迹自动清空");
    }

    // 查找离当前点最近的未占用预设点
    Point find_nearest_unoccupied_point(
        const Point& current_pos, 
        const std::vector<Point>& preset_points, 
        std::unordered_set<int>& occupied_indices)
    {
        if (preset_points.empty()) {
            RCLCPP_WARN(this->get_logger(), "预设点位列表为空，返回默认点(0,0)");
            return Point(0.0f, 0.0f);
        }

        int best_idx = -1;
        float min_dist_sq = 1e9f;

        for (size_t i = 0; i < preset_points.size(); ++i) {
            if (occupied_indices.count(static_cast<int>(i))) continue;

            const Point& p = preset_points[i];
            float dist_sq = current_pos.distance_sq(p);

            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                best_idx = static_cast<int>(i);

                if (min_dist_sq < 1e-4f) break;
            }
        }

        if (best_idx == -1) {
            for (size_t i = 0; i < preset_points.size(); ++i) {
                if (!occupied_indices.count(static_cast<int>(i))) {
                    best_idx = static_cast<int>(i);
                    break;
                }
            }
            if (best_idx == -1) best_idx = 0;
        }

        occupied_indices.insert(best_idx);
        return preset_points[static_cast<size_t>(best_idx)];
    }

    //生成指定数字的海龟并移动到对应点位
    bool generate_number_turtles(int num)
    {
        if (!number_configs_.count(num)) {
            RCLCPP_ERROR(this->get_logger(), "数字%d的配置不存在！", num);
            return false;
        }

        // 1. 先删除所有旧海龟 → 轨迹自动清空（替代 clear）
        kill_all_our_turtles();

        // 2. 获取数字配置
        size_t turtle_count = number_configs_[num].first;
        const std::vector<Point>& preset_points = number_configs_[num].second;

        RCLCPP_INFO(this->get_logger(), "开始绘制数字%d，需要创建%zu只海龟", num, turtle_count);

        std::uniform_real_distribution<float> theta_dist_(0.0f, 6.283f);
        std::unordered_set<int> occupied_indices;

        // 3. 循环创建海龟
        for (size_t i = 1; i <= turtle_count; ++i) {
            std::string turtle_name = "turtle_num_" + std::to_string(num) + "_" + std::to_string(static_cast<int>(i));

            float init_x = xy_dist_(random_gen_);
            float init_y = xy_dist_(random_gen_);
            float init_theta = theta_dist_(random_gen_);

            // 创建海龟
            auto spawn_req = std::make_shared<turtlesim::srv::Spawn::Request>();
            spawn_req->x = init_x;
            spawn_req->y = init_y;
            spawn_req->theta = init_theta;
            spawn_req->name = turtle_name;

            auto spawn_future = spawn_client_->async_send_request(spawn_req);
            auto spawn_result = rclcpp::spin_until_future_complete(this->get_node_base_interface(), spawn_future);

            if (spawn_result != rclcpp::FutureReturnCode::SUCCESS || !spawn_future.get()) {
                RCLCPP_WARN(this->get_logger(), "创建海龟%s失败，跳过", turtle_name.c_str());
                continue;
            }

            current_turtles_.push_back(turtle_name);
            RCLCPP_INFO(this->get_logger(), "成功创建海龟：%s", turtle_name.c_str());

            // 移动到目标点
            Point current_pos(init_x, init_y);
            Point target_pos = find_nearest_unoccupied_point(current_pos, preset_points, occupied_indices);

            auto teleport_client = this->create_client<turtlesim::srv::TeleportAbsolute>("/" + turtle_name + "/teleport_absolute");
            if (!teleport_client->wait_for_service(std::chrono::seconds(1))) {
                RCLCPP_WARN(this->get_logger(), "海龟%s的瞬移服务不可用", turtle_name.c_str());
                continue;
            }

            auto teleport_req = std::make_shared<turtlesim::srv::TeleportAbsolute::Request>();
            teleport_req->x = target_pos.x;
            teleport_req->y = target_pos.y;
            teleport_req->theta = init_theta;

            auto teleport_future = teleport_client->async_send_request(teleport_req);
            rclcpp::spin_until_future_complete(this->get_node_base_interface(), teleport_future);

            std::this_thread::sleep_for(std::chrono::milliseconds(80));
        }

        RCLCPP_INFO(this->get_logger(), "数字%d绘制完成！", num);
        return true;
    }

    // 加载数字配置文件
    bool load_number_configs()
    {
        try {
            auto pkg_dir = ament_index_cpp::get_package_share_directory("turtles_control");
            std::string config_path = pkg_dir + "/config/number_configs.json";

            std::ifstream config_file(config_path);
            if (!config_file.is_open()) {
                RCLCPP_ERROR(this->get_logger(), "无法打开配置文件：%s", config_path.c_str());
                return false;
            }

            json config_json;
            config_file >> config_json;

            for (auto& [key, value] : config_json.items()) {
                int num = std::stoi(key);
                size_t turtle_count = static_cast<size_t>(value["count"]);
                std::vector<Point> preset_points;

                for (auto& p : value["points"]) {
                    float x = p[0];
                    float y = p[1];
                    if (x < 0.0f || x > 11.0f || y < 0.0f || y > 11.0f) {
                        RCLCPP_WARN(this->get_logger(), "数字%d的点位(%.2f,%.2f)超出范围，已过滤", num, x, y);
                        continue;
                    }
                    preset_points.emplace_back(x, y);
                }

                while (preset_points.size() < turtle_count) {
                    float x = xy_dist_(random_gen_);
                    float y = xy_dist_(random_gen_);
                    preset_points.emplace_back(x, y);
                }

                number_configs_[num] = {turtle_count, preset_points};
            }

            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "加载配置异常：%s", e.what());
            return false;
        }
    }

    // 交互式循环
    void run_interactive_loop()
    {
        std::string input;
        while (rclcpp::ok()) {
            std::cout << "\n请输入要绘制的数字(0-9)或q退出：";
            std::cin >> input;

            if (input == "q" || input == "Q") {
                RCLCPP_INFO(this->get_logger(), "退出中...");
                kill_all_our_turtles();
                rclcpp::shutdown();
                return;
            }

            try {
                int num = std::stoi(input);
                if (num < 0 || num > 9) {
                    std::cout << "请输入 0-9 或 q\n";
                    continue;
                }
                generate_number_turtles(num);
            } catch (...) {
                std::cout << "输入错误！\n";
            }
        }
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NumberTurtleController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
