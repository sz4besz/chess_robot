
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <iostream>


#include <sstream>
#include <string>
#include <thread>
#include "engine_client.h"
#include "game_state.h"
#include "chess_robot/robot_controller.h"
#include <geometry_msgs/msg/point.hpp>
#include <vector>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>


const char DOWN_ORIENTATION[] = ", 2.219, -2.261, 0]";
const char CAMERA_ORIENTATION[] = ", 2.398, -2.377, 2.468]";
const int WAIT_SECONDS = 3;
const int MOVE_WAIT_SECONDS = 5;
const int OPEN = 40;
const int CLOSE = 5;
const int FORCE = 20;

const geometry_msgs::msg::Point ChessRobotController::HOME_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = -0.09272;
    p.y = -0.22588;
    p.z = -0.09735;
    return p;
}();

const geometry_msgs::msg::Point ChessRobotController::CAMERA_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = 0.19382;
    p.y = -0.22495;
    p.z = 0.19537;
    return p;
}();

// TODO 
const geometry_msgs::msg::Point ChessRobotController::GRAVEYARD_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = 0.30;
    p.y = 0.00;
    p.z = 0.40;
    return p;
}();

const double ChessRobotController::GRIP_HEIGHT = -0.1818;




ChessRobotController::ChessRobotController() :  Node("chess_robot_controller"), gs()
{
    RCLCPP_INFO(this->get_logger(), "Creating Robot Controller...");
    
    board_vision_client_ = this->create_client<std_srvs::srv::Trigger>("get_chess_fen");
    tile_vision_client_  = this->create_client<std_srvs::srv::Trigger>("get_tile");

    urscript_pub_ = this->create_publisher<std_msgs::msg::String>("/urscript_interface/script_command", 10);
}


void ChessRobotController::run_chess_game() 
{
    this->engine = EngineClient("127.0.0.1", 9000);
    
    std::cout << "Set ELO of robot: ";
    int elo = 1200;
    std::cin >> elo;
    engine.setElo(elo);


    while(rclcpp::ok()) {
        
        std::string line = engine.readLine();
        // Step 1: wait for input
        if(line.empty()) continue;

        
        if(line.find("TRIGGER") != std::string::npos){

            // Step 2: request new board state
            std::string newBoard = take_picture();
            RCLCPP_INFO(this->get_logger(), "FEN: %s", newBoard.c_str());

            // Step 3: detect move, make fen updates
            this->gs.detectMove(newBoard);
            std::string newFen = this->gs.buildFEN();

            // Step 4: ask engine for best move
            engine.sendCommand("position fen " + newBoard); 
            engine.sendCommand("go depth 15"); 
        }

        if(line.find("bestmove") != std::string::npos) {
            // Step 4: Engine responds 
            RCLCPP_INFO(this->get_logger(), "Engine move found: %s", line.c_str());
            
            if (line.length() < 13 || line.find("(none)") != std::string::npos) {
                RCLCPP_INFO(this->get_logger(), "Game over or no move available.");
                continue; // Skip execution
            }

            // engine respond: bestmove e4e5 ponder e7e5, we need e4e5
            size_t space_idx = line.find(' ', 9);
            std::string bestmove;

            if (space_idx == std::string::npos) {
                // No space found after the move, read to the end of the line
                bestmove = line.substr(9); 
            } else {
                // Space found, slice exactly up to the space
                bestmove = line.substr(9, space_idx - 9); 
            } 
            
            // Step 5: asks for centers
            auto centers = request("centers");
            if (centers.empty()) {
                RCLCPP_ERROR(this->get_logger(), "Vision frame dropped. Aborting move execution.");
                continue; 
}
            this->board_coordinates_ = pixelsToTCP(centers);
            
            // Step 6: parse the move type
            Tile fromTile = this->gs.AlgebraicToTile(bestmove.substr(0,2));
            Tile toTile = this->gs.AlgebraicToTile(bestmove.substr(2,2));
            MoveType type = this->gs.getMoveType(fromTile, toTile);

            // Step 6: make blacks move in GameState
            this->gs.move(fromTile, toTile);

            // Step 7: make the physical move
            executeMove(fromTile, toTile, type);
            
    }
           
    }
}

std::string ChessRobotController::request(std::string type) {

    auto client = (type == "board") ? board_vision_client_ : tile_vision_client_;

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto result_future = client->async_send_request(request);

    if (result_future.wait_for(std::chrono::seconds(5)) == std::future_status::ready) {
        auto response = result_future.get();
        if (response->success) {
            return response->message; 
        }
    }
    
    RCLCPP_ERROR(this->get_logger(), "Vision request timed out or failed.");
    return "";
}

std::vector<geometry_msgs::msg::Point> ChessRobotController::pixelsToTCP(std::string centers){

    std::stringstream ss(centers);
    std::vector<geometry_msgs::msg::Point> coords(64);
    std::string token;

    for(int i = 0; i < 64; ++i){
        if (!(ss >> token)) break;
        size_t comma = token.find(',');
        
        // Directly assign the physical coordinates
        coords[i].x = std::stod(token.substr(0, comma));
        coords[i].y = std::stod(token.substr(comma + 1));
        coords[i].z = GRIP_HEIGHT;
    }

    return coords;
}

void ChessRobotController::executeMove(Tile fromTile, Tile toTile, MoveType type){

    int from_idx = static_cast<int>(fromTile);
    int to_idx = static_cast<int>(toTile);
    geometry_msgs::msg::Point from_pt = board_coordinates_[from_idx];
    geometry_msgs::msg::Point to_pt   = board_coordinates_[to_idx];
    

    switch(type){
        case MoveType::NORMAL: {
            // Pick up and place
            move_piece(from_pt, to_pt);
            break;
        }
        case MoveType::CAPTURE: {
            // Remove piece then place
            move_piece(to_pt, GRAVEYARD_POS);
            move_piece(from_pt, to_pt);
            break;
        }
        case MoveType::QCASTLE: {
            // Move king then rook from A8 (0) to D8 (3)
            move_piece(from_pt, to_pt);
            move_piece(board_coordinates_[0], board_coordinates_[3]);
            break;
        }
        case MoveType::KCASTLE: {
            // Move king then rook from H8 (7) to F8 (5)
            move_piece(from_pt, to_pt);
            move_piece(board_coordinates_[7], board_coordinates_[5]);
            break;
        }
        case MoveType::PROMOTION: {
            // 
            break;
        }
         case MoveType::PROMOTION_CAPTURE: {
            //
            break;
        }
        case MoveType::EN_PASSANT_CAPTURE: {
            // Move pawn then remove behind
            move_piece(from_pt, to_pt);
            move_piece(board_coordinates_[static_cast<int>(toTile)-8],GRAVEYARD_POS);
            break;
        }

        // Return home
        movel(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);

    }

}

void ChessRobotController::set_gripper(int width, int force){
    std::string cmd = "python3 /home/mates/onlab/src/chess_robot/scripts/robot_script/gripper.py " 
                      "--width " + std::to_string(width*10) + " --force " + std::to_string(force*10);
    std::system(cmd.c_str());

}

void ChessRobotController::movel(geometry_msgs::msg::Point pt, float height, std::string orientation) {

    std::string x = std::to_string(pt.x);
    std::string y = std::to_string(pt.y);
    std::string z = std::to_string(height);

    std::string script = "def move():\n";
    
    script += "movel(p[" + x + ", " + y + ", " + z + orientation + ", a = 1.2, v=0.1, r=0)\n"; 
    script += "end\n";

    std_msgs::msg::String msg;
    msg.data = script;
    urscript_pub_->publish(msg);

}

void ChessRobotController::movel_home_pos(){
    
    std::string x = std::to_string(HOME_POS.x);
    std::string y = std::to_string(HOME_POS.y);
    std::string z = std::to_string(HOME_POS.z);

    std::string script = "def move():\n";
    
    script += "movel(p[" + x + ", " + y + ", " + z + DOWN_ORIENTATION + ", a = 1.2, v=0.1, r=0)\n"; 
    script += "end\n";

    std_msgs::msg::String msg;
    msg.data = script;
    urscript_pub_->publish(msg);

}

void ChessRobotController::move_piece(geometry_msgs::msg::Point from_pt, geometry_msgs::msg::Point to_pt){

    // Hover above pickup
    movel(from_pt, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));
    
    // OPEN GRIPPER (30mm, 20N)
    set_gripper(OPEN, FORCE);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Descend to piece
    movel(from_pt, GRIP_HEIGHT, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));
    
    // CLOSE GRIPPER (10mm, 20N)
    set_gripper(CLOSE, FORCE);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Ascend with piece
    movel(from_pt, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Hover above target
    movel(to_pt, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Descend to drop
    movel(to_pt, GRIP_HEIGHT + 0.02, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // OPEN GRIPPER to drop piece
    set_gripper(OPEN, FORCE);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Ascend from target
    movel(to_pt, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));
}

void ChessRobotController::movej(geometry_msgs::msg::Point pt, float height, std::string orientation) {

    std::string x = std::to_string(pt.x);
    std::string y = std::to_string(pt.y);
    std::string z = std::to_string(height);

    std::string script = "def move():\n";
    script += "  movej(p[" + x + ", " + y + ", " + z + orientation + ", a=1.0, v=0.2, r=0)\n"; 
    script += "end\n";

    std_msgs::msg::String msg;
    msg.data = script;
    urscript_pub_->publish(msg);
}
                                                                               
void ChessRobotController::movej_camera_pos() {

    // Return home
    movel(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(MOVE_WAIT_SECONDS));

    // Move back camera
    movej(CAMERA_POS, CAMERA_POS.z, CAMERA_ORIENTATION);



}

void ChessRobotController::movej_home_pos() {
    movej(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
}

std::string ChessRobotController::take_picture(){

    movej_camera_pos();
    std::this_thread::sleep_for(std::chrono::seconds(MOVE_WAIT_SECONDS + 1));

    std::string board = request("board");
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    movej_home_pos();
    std::this_thread::sleep_for(std::chrono::seconds(MOVE_WAIT_SECONDS));

    return board;

}


void ChessRobotController::runDebug(){

    RCLCPP_INFO(this->get_logger(), "Starting debug movement test...");
    std::this_thread::sleep_for(std::chrono::seconds(2));

    geometry_msgs::msg::Point from;
    from.x = -0.07065;
    from.y = -0.30793;

    geometry_msgs::msg::Point to;
    to.x = 0.05844;
    to.y = -0.30794;
    
    int choice = -1;
    while (rclcpp::ok() && choice != 0) {
        std::cout << "\nSelect an action:\n"
                  << "1. Move to camera position (movej)\n"
                  << "2. Move to home position (movej)\n"
                  << "3. Move to home position (movel)\n"
                  << "4. Execute normal move\n"
                  << "5. Request board\n"
                  << "6. Open gripper\n"
                  << "7. Close gripper\n"
                  << "8. Test move\n"
                  << "0. Exit\n"
                  << "Choice: " << std::flush;

        if (!(std::cin >> choice)) {
            std::cin.clear();
            std::cin.ignore(10000, '\n');
            RCLCPP_WARN(this->get_logger(), "Invalid input. Enter a number.");
            continue;
        }

        switch (choice) {
            case 1:
                movej_camera_pos();
                break;
            case 2:
                movej_home_pos();
                break;
            case 3:
                movel_home_pos();
                break;
            case 4:
                move_piece(from, to);
                break;
            case 5:      
                RCLCPP_INFO(this->get_logger(), "FEN: %s", request("board").c_str());
                break;
            case 6:
                set_gripper(OPEN,FORCE);
                break;
            case 7:
                set_gripper(CLOSE, FORCE);
                break;
            case 8:
            {
                auto centers = request("centers");
                if (centers.empty()) RCLCPP_ERROR(this->get_logger(), "Vision frame dropped. Aborting move execution.");
                this->board_coordinates_ = pixelsToTCP(centers);
                move_piece(board_coordinates_[0], board_coordinates_[63]);
                break;
            }

            case 0:
                RCLCPP_INFO(this->get_logger(), "Debug movement test stopped.");
                break;
            default:
                RCLCPP_WARN(this->get_logger(), "Unknown choice.");
                break;
        }
    }

}
