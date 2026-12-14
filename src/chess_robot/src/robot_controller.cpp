
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cctype>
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


const char DOWN_ORIENTATION[] = ", 2.20736, -2.19195, 0.01793]";
const char CAMERA_ORIENTATION[] = ", -1.14477, 1.17878, -1.15330]";
const int WAIT_SECONDS = 2;
const int MOVE_WAIT_SECONDS = 2;
const int OPEN = 40;
const int CLOSE = 0;
const int FORCE = 20;

const geometry_msgs::msg::Point ChessRobotController::HOME_POS = [](){
    geometry_msgs::msg::Point p;
p.x = -0.12244;
p.y = -0.40907;
p.z = -0.13672;
    return p;
}();

const geometry_msgs::msg::Point ChessRobotController::CAMERA_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = 0.21175;
    p.y = -0.38673;
    p.z = 0.18453;
    return p;
}();

const double ChessRobotController::GRIP_HEIGHT = -0.1836;
const double ChessRobotController::RELEASE_HEIGHT = -0.1786;



ChessRobotController::ChessRobotController() :  Node("chess_robot_controller"), gs()
{
    RCLCPP_INFO(this->get_logger(), "Creating Robot Controller...");
    
    board_vision_client_ = this->create_client<std_srvs::srv::Trigger>("get_chess_fen");
    tile_vision_client_  = this->create_client<std_srvs::srv::Trigger>("get_tile");

    urscript_pub_ = this->create_publisher<std_msgs::msg::String>("/urscript_interface/script_command", 10);
}

std::string ChessRobotController::moveTypeToString(MoveType type)
{
    switch (type) {
        case MoveType::NORMAL: return "normal move";
        case MoveType::CAPTURE: return "capture";
        case MoveType::EN_PASSANT_CAPTURE: return "en passant capture";
        case MoveType::QCASTLE: return "queenside castle";
        case MoveType::KCASTLE: return "kingside castle";
        case MoveType::PROMOTION: return "promotion";
        case MoveType::PROMOTION_CAPTURE: return "promotion capture";
    }
    return "unknown move";
}


void ChessRobotController::run_chess_game() 
{
    std::cout << "Set ELO of robot: ";
    int elo = 1200;
    std::cin >> elo;
    std::cin.ignore();
    if (!engine.setElo(elo)) {
        RCLCPP_ERROR(this->get_logger(), "Could not configure Stockfish.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Chess game started (ELO %d).", elo);

    bool checkmate = false;
    bool waitingForTrigger = true;
    GameState backupState = this->gs;

    while(rclcpp::ok()) {
        
        std::string line;
        if (waitingForTrigger) {
            std::cout << "Press Enter to start the next cycle (or q to quit): " << std::flush;
            if (!std::getline(std::cin, line) || line == "q" || line == "Q") break;
            line = "TRIGGER";
            RCLCPP_INFO(this->get_logger(), "Waiting for operator to start the next cycle.");
        } else {
            line = engine.readLine();
            if (line.empty()) {
                RCLCPP_ERROR(this->get_logger(), "Stockfish connection closed while waiting for a response.");
                return;
            }
        }

        if(line.empty()) continue;

        
        if(line.find("TRIGGER") != std::string::npos){
            waitingForTrigger = false;
            checkmate = false;
            backupState = this->gs;

            // Step 2: request new board state
            RCLCPP_INFO(this->get_logger(), "Moving to camera position and capturing the board.");
            std::string newBoard = take_picture();
            RCLCPP_INFO(this->get_logger(), "FEN: %s", newBoard.c_str());

            // Step 3: detect move, make fen updates
            if (newBoard != this->gs.getBoard()) {
                this->gs.detectMove(newBoard);
            }
            std::string newFen = this->gs.buildFEN();

            // Step 4: ask engine for best move
            engine.sendCommand("position fen " + newFen); 
            engine.sendCommand("go depth 15"); 
            RCLCPP_INFO(this->get_logger(), "Waiting for Stockfish to calculate a move.");
        }

        if (line.find(" score mate 0") != std::string::npos) {
            checkmate = true;
        }

        if(line.find("bestmove") != std::string::npos) {
            waitingForTrigger = true;
            // Step 4: Engine responds 
            RCLCPP_INFO(this->get_logger(), "Engine move found: %s", line.c_str());
            
            if (line.find("(none)") != std::string::npos) {
                if (checkmate) {
                    RCLCPP_INFO(this->get_logger(), "Checkmate.");
                } else if (this->gs.fen.halfMove >= 150) {
                    RCLCPP_INFO(this->get_logger(), "Draw by the 75-move rule.");
                } else {
                    RCLCPP_INFO(this->get_logger(), "Stalemate.");
                }
                break;
            }

            if (this->gs.fen.halfMove >= 150) {
                RCLCPP_INFO(this->get_logger(), "Draw by the 75-move rule.");
                break;
            }

            if (line.length() < 13) {
                RCLCPP_INFO(this->get_logger(), "Invalid or incomplete engine move.");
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
            RCLCPP_INFO(this->get_logger(), "Requesting board-square coordinates.");
            this->board_coordinates_ = pixelsToTCP(centers);
            
            // Step 6: parse the move type
            Tile fromTile = this->gs.AlgebraicToTile(bestmove.substr(0,2));
            Tile toTile = this->gs.AlgebraicToTile(bestmove.substr(2,2));
            MoveType type = this->gs.getMoveType(fromTile, toTile);

            std::string fromSquare = this->gs.tileToAlgebraic(fromTile);
            std::string toSquare = this->gs.tileToAlgebraic(toTile);
            for (char& squareChar : fromSquare) {
                squareChar = static_cast<char>(std::toupper(static_cast<unsigned char>(squareChar)));
            }
            for (char& squareChar : toSquare) {
                squareChar = static_cast<char>(std::toupper(static_cast<unsigned char>(squareChar)));
            }

            char promotionPiece = 'q';
            if (bestmove.size() > 4) {
                switch (std::tolower(static_cast<unsigned char>(bestmove[4]))) {
                    case 'r': promotionPiece = 'r'; break;
                    case 'b': promotionPiece = 'b'; break;
                    case 'n': promotionPiece = 'n'; break;
                    default: promotionPiece = 'q'; break;
                }
            }

            std::string safetyConfirmation;
            std::cout << "Is the " << moveTypeToString(type) << " from " << fromSquare
                      << " to " << toSquare << " safe? [Y/N]: " << std::flush;
            if (!std::getline(std::cin, safetyConfirmation)) {
                RCLCPP_ERROR(this->get_logger(), "Unable to read move safety confirmation.");
                this->gs = backupState;
                return;
            }
            if (safetyConfirmation != "y" && safetyConfirmation != "Y") {
                RCLCPP_WARN(this->get_logger(), "Move cancelled; restoring the saved board state.");
                this->gs = backupState;
                continue;
            }

            // Apply the engine move before executing it physically.
            this->gs.move(fromTile, toTile,
                          (type == MoveType::PROMOTION || type == MoveType::PROMOTION_CAPTURE)
                              ? promotionPiece : ' ');

            // Step 7: make the physical move
            executeMove(fromTile, toTile, type);
            RCLCPP_INFO(this->get_logger(), "Executing move %s to %s.",
                        fromSquare.c_str(), toSquare.c_str());

            std::string confirmation;
            std::cout << "Move accepted? [Y/N]: " << std::flush;
            if (!std::getline(std::cin, confirmation)) {
                RCLCPP_ERROR(this->get_logger(), "Unable to read move acceptance.");
                this->gs = backupState;
                return;
            }
            if (confirmation != "y" && confirmation != "Y") {
                RCLCPP_WARN(this->get_logger(), "Move rejected; restoring the saved board state.");
                this->gs = backupState;
            }

            if (this->gs.fen.halfMove >= 150) {
                RCLCPP_INFO(this->get_logger(), "Draw by the 75-move rule.");
                break;
            }
            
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

geometry_msgs::msg::Point ChessRobotController::getReservePos(bool usePromotionSpot) {
    const std::string topSquare = usePromotionSpot ? "c8" : "b8";
    const std::string belowSquare = usePromotionSpot ? "c7" : "b7";
    int top_idx = static_cast<int>(this->gs.AlgebraicToTile(topSquare));
    int below_idx = static_cast<int>(this->gs.AlgebraicToTile(belowSquare));

    geometry_msgs::msg::Point top = this->board_coordinates_[top_idx];
    geometry_msgs::msg::Point below = this->board_coordinates_[below_idx];

    geometry_msgs::msg::Point reserve;
    reserve.x = top.x + (top.x - below.x);
    reserve.y = top.y + (top.y - below.y);
    reserve.z = GRIP_HEIGHT;

    RCLCPP_INFO(this->get_logger(), "Reserve pos from %s/%s: (%.4f, %.4f)",
                topSquare.c_str(), belowSquare.c_str(), reserve.x, reserve.y);
    return reserve;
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
            move_piece(to_pt, getReservePos());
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
            move_piece(getReservePos(true), to_pt);
            move_piece(from_pt, getReservePos(true));
            break;
        }
        case MoveType::PROMOTION_CAPTURE: {
            move_piece(to_pt, getReservePos());
            move_piece(getReservePos(true), to_pt);
            move_piece(from_pt, getReservePos(true));
            break;
        }
        case MoveType::EN_PASSANT_CAPTURE: {
            // Move pawn then remove behind
            move_piece(from_pt, to_pt);
            move_piece(board_coordinates_[static_cast<int>(toTile)-8], getReservePos());
            break;
        }
    }

    movel(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
}

void ChessRobotController::executeUserMove() {
    std::string from_str, to_str;

    std::cout << "Enter source (a1-h8 or 'res'): ";
    std::cin >> from_str;
    std::cout << "Enter target (a1-h8 or 'res'): ";
    std::cin >> to_str;

    auto isValidInput = [](const std::string& value) {
        if (value == "res") return true;
        return value.length() == 2 &&
               (value[0] >= 'a' && value[0] <= 'h') &&
               (value[1] >= '1' && value[1] <= '8');
    };

    if (!isValidInput(from_str) || !isValidInput(to_str)) {
        RCLCPP_ERROR(this->get_logger(), "Invalid input. Use algebraic notation (a1-h8) or 'res'.");
        return;
    }

    std::string centers = request("centers");
    if (centers.empty()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to retrieve tile centers from the latest image.");
        return;
    }
    this->board_coordinates_ = pixelsToTCP(centers);

    auto resolvePoint = [&](const std::string& value) -> geometry_msgs::msg::Point {
        if (value == "res") return getReservePos();
        Tile tile = this->gs.AlgebraicToTile(value);
        return this->board_coordinates_[static_cast<int>(tile)];
    };

    geometry_msgs::msg::Point from_pt = resolvePoint(from_str);
    geometry_msgs::msg::Point to_pt = resolvePoint(to_str);

    RCLCPP_INFO(this->get_logger(), "Moving piece from %s to %s...", from_str.c_str(), to_str.c_str());
    move_piece(from_pt, to_pt);
    movel_home_pos();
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
    
    script += "movel(p[" + x + ", " + y + ", " + z + orientation + ", a = 0.5, v=0.2, r=0)\n"; 
    script += "end\nmove()\n";

    std_msgs::msg::String msg;
    msg.data = script;
    urscript_pub_->publish(msg);

}

void ChessRobotController::movel_home_pos(){
    
    std::string x = std::to_string(HOME_POS.x);
    std::string y = std::to_string(HOME_POS.y);
    std::string z = std::to_string(HOME_POS.z);

    std::string script = "def move():\n";
    
    script += "movel(p[" + x + ", " + y + ", " + z + DOWN_ORIENTATION + ", a = 0.5, v=0.5, r=0)\n"; 
    script += "end\nmove()\n";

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
    movel(to_pt, RELEASE_HEIGHT, DOWN_ORIENTATION);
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
    script += "  movej(p[" + x + ", " + y + ", " + z + orientation + ", a=0.5, v=0.5, r=0)\n"; 
    script += "end\nmove()\n";

    std_msgs::msg::String msg;
    msg.data = script;
    urscript_pub_->publish(msg);
}
                                                                               
void ChessRobotController::movej_camera_pos() {

    // Return home
    movel(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
    std::this_thread::sleep_for(std::chrono::seconds(WAIT_SECONDS));

    // Move back camera
    movej(CAMERA_POS, CAMERA_POS.z, CAMERA_ORIENTATION);



}

void ChessRobotController::movej_home_pos() {
    movej(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
}

std::string ChessRobotController::take_picture(){

    movej_camera_pos();
    std::this_thread::sleep_for(std::chrono::seconds(5));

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
                  << "9. Execute user move\n"
                  << "10. Set full FEN\n"
                  << "11. Reset game state\n"
                  << "12. Start chess game\n"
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
                if (centers.empty()){
                    RCLCPP_ERROR(this->get_logger(), "Vision frame dropped. Aborting move execution.");
                    break;
                } 
                this->board_coordinates_ = pixelsToTCP(centers);
                move_piece(board_coordinates_[0], board_coordinates_[63]);
                break;
            }
            case 9:
                executeUserMove();
                break;
            case 10:
            {
                std::cin.ignore(10000, '\n');
                std::cout << "Enter full FEN: " << std::flush;
                std::string fullFen;
                if (!std::getline(std::cin, fullFen)) {
                    RCLCPP_WARN(this->get_logger(), "Could not read FEN input.");
                    break;
                }

                std::istringstream fenInput(fullFen);
                std::string position;
                std::string activeColor;
                std::string castling;
                std::string enPassant;
                int halfMove = 0;
                int fullMove = 1;
                fenInput >> position >> activeColor >> castling >> enPassant >> halfMove >> fullMove;

                this->gs.FENtoBoard(position);
                this->gs.fen.pos = position;
                this->gs.fen.activeColor = activeColor;
                this->gs.fen.castling = castling;
                this->gs.fen.enPassant = enPassant;
                this->gs.fen.halfMove = halfMove;
                this->gs.fen.fullMove = fullMove;
                RCLCPP_INFO(this->get_logger(), "Game state set to: %s", this->gs.buildFEN().c_str());
                break;
            }
            case 11:
                this->gs.reset();
                RCLCPP_INFO(this->get_logger(), "Game state reset to the default position.");
                break;
            case 12:
                run_chess_game();
                break;

            case 0:
                RCLCPP_INFO(this->get_logger(), "Debug movement test stopped.");
                break;
            default:
                RCLCPP_WARN(this->get_logger(), "Unknown choice.");
                break;
        }
    }

}
