#ifndef ROBOT_CONTROLLER_HPP
#define ROBOT_CONTROLLER_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>

#include "chess_robot/engine_client.h"
#include "chess_robot/game_state.h"
#include "ur_msgs/action/send_script.hpp"

class ChessRobotController : public rclcpp::Node {
private:

    using SendScript = ur_msgs::action::SendScript;

    static std::string moveTypeToString(MoveType type);
    bool executeScript(const std::string& script);
    bool loadBoardCoordinates();
    bool getBoardTilePosition(const std::string& tileName, geometry_msgs::msg::Point& point);
    bool moveToTileFromPrompt();
    void requestBoardAndRefreshTiles();

    rclcpp_action::Client<SendScript>::SharedPtr script_action_client_;

    EngineClient engine;
    GameState gs;

    static const geometry_msgs::msg::Point HOME_POS;
    static const geometry_msgs::msg::Point CAMERA_POS;
    static const double GRIP_HEIGHT;
    static const double RELEASE_HEIGHT;

    std::vector<geometry_msgs::msg::Point> board_coordinates_;

public:
    ChessRobotController();
    void runDebug();
    void run_chess_game(bool startAtCamera = false);
    void executeUserMove();
    geometry_msgs::msg::Point getReservePos(bool useSecondSpot = false);
    
    std::string request(std::string type);
    
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr board_vision_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr tile_vision_client_;
    
    std::vector<geometry_msgs::msg::Point> pixelsToTCP(std::string centers);
    bool executeMove(Tile fromTile, Tile toTile, MoveType type);
    std::string take_picture();

    bool movel(geometry_msgs::msg::Point pt, float height, std::string orientation);
    bool move_piece(geometry_msgs::msg::Point from_pt, geometry_msgs::msg::Point to_pt);
    bool movel_home_pos();

    bool movej(geometry_msgs::msg::Point pt, float height, std::string orientation);
    bool movej_camera_pos();
    bool movej_home_pos();

    bool set_gripper(int width, int force);

};

#endif // ROBOT_CONTROLLER_HPP