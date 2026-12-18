
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cctype>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <iostream>
#include <chrono>
#include <future>
#include <sstream>
#include <string>
#include <thread>
#include "engine_client.h"
#include "game_state.h"
#include "chess_robot/robot_controller.h"
#include <geometry_msgs/msg/point.hpp>
#include <vector>
#include <std_srvs/srv/trigger.hpp>


const char DOWN_ORIENTATION[] = ", 2.20736, -2.19195, 0.01793]";
const char CAMERA_ORIENTATION[] = ", -1.14477, 1.17878, -1.15330]";
const int OPEN = 15;
const int CLOSE = 0;
const int FORCE = 20;

const geometry_msgs::msg::Point ChessRobotController::HOME_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = -0.12244;
    p.y = -0.40907;
    p.z = -0.08672;
    return p;
}();

const geometry_msgs::msg::Point ChessRobotController::CAMERA_POS = [](){
    geometry_msgs::msg::Point p;
    p.x = 0.21175;
    p.y = -0.38673;
    p.z = 0.25453;
    return p;
}();

const double ChessRobotController::GRIP_HEIGHT = -0.1836;
const double ChessRobotController::RELEASE_HEIGHT = -0.1786;



ChessRobotController::ChessRobotController() :  Node("chess_robot_controller"), gs()
{
    RCLCPP_INFO(this->get_logger(), "Creating Robot Controller...");
    
    board_vision_client_ = this->create_client<std_srvs::srv::Trigger>("get_chess_fen");
    tile_vision_client_  = this->create_client<std_srvs::srv::Trigger>("get_tile");

    script_action_client_ = rclcpp_action::create_client<SendScript>(
        this, "/urscript_interface/execute_script");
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

bool ChessRobotController::executeScript(const std::string& script)
{
    if (!script_action_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(this->get_logger(), "URScript execution action is unavailable.");
        return false;
    }

    SendScript::Goal goal;
    goal.program = script;
    goal.script_name = "chess_robot_motion";
    goal.start_timeout.sec = 5;
    goal.fail_on_warnings = true;

    auto goal_handle_future = script_action_client_->async_send_goal(goal);
    if (goal_handle_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
        RCLCPP_ERROR(this->get_logger(), "Timed out waiting for URScript goal acceptance.");
        return false;
    }

    auto goal_handle = goal_handle_future.get();
    if (!goal_handle) {
        RCLCPP_ERROR(this->get_logger(), "URScript execution goal was rejected.");
        return false;
    }

    auto result_future = script_action_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(120)) != std::future_status::ready) {
        RCLCPP_ERROR(this->get_logger(), "Timed out waiting for URScript completion; cancelling the script.");
        script_action_client_->async_cancel_goal(goal_handle);
        return false;
    }

    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        !result.result || !result.result->success) {
        const std::string message = result.result ? result.result->message : "No result was returned.";
        RCLCPP_ERROR(this->get_logger(), "URScript execution failed: %s", message.c_str());
        return false;
    }

    return true;
}


void ChessRobotController::run_chess_game(bool startAtCamera)
{
    std::cout << "Set ELO of robot: ";
    int elo = 1200;
    std::cin >> elo;
    std::cin.ignore();
    if (!engine.setElo(elo)) {
        RCLCPP_ERROR(this->get_logger(), "Could not configure Stockfish.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Chess game started (ELO %d, start at camera: %s).",
                elo, startAtCamera ? "yes" : "no");
    RCLCPP_INFO(this->get_logger(), "Starting game FEN: %s", this->gs.buildFEN().c_str());

    bool checkmate = false;
    bool waitingForTrigger = true;
    bool robotAtCamera = startAtCamera;
    GameState backupState = this->gs;

    while(rclcpp::ok()) {
        
        std::string line;
        if (waitingForTrigger) {
            RCLCPP_INFO(this->get_logger(), "Waiting for the operator to start the next game cycle.");
            std::cout << "Press Enter to start the next cycle (or q to quit): " << std::flush;
            if (!std::getline(std::cin, line) || line == "q" || line == "Q") {
                RCLCPP_INFO(this->get_logger(), "Game stopped by operator.");
                break;
            }
            line = "TRIGGER";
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

            RCLCPP_INFO(this->get_logger(), "Starting board scan cycle.");
            if (!robotAtCamera) {
                RCLCPP_INFO(this->get_logger(), "Moving to camera position for board scan.");
                if (!movej_camera_pos()) {
                    RCLCPP_ERROR(this->get_logger(), "Could not move to camera position.");
                    return;
                }
            }
            robotAtCamera = true;
            RCLCPP_INFO(this->get_logger(), "Capturing the current board.");
            std::this_thread::sleep_for(std::chrono::seconds(1));
            std::string newBoard = request("board");
            RCLCPP_INFO(this->get_logger(), "Returning home after board scan.");
            if (!movej_home_pos()) {
                RCLCPP_ERROR(this->get_logger(), "Could not move home after capturing the board.");
                return;
            }
            robotAtCamera = false;
            if (newBoard.empty()) {
                RCLCPP_ERROR(this->get_logger(), "Could not capture the board; stopping the game.");
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Detected board placement FEN: %s", newBoard.c_str());

            // Step 3: detect move, make fen updates
            if (newBoard != this->gs.getBoard()) {
                RCLCPP_INFO(this->get_logger(), "Board changed from %s to %s.",
                            this->gs.getBoard().c_str(), newBoard.c_str());
                if (!this->gs.isMoveValid(newBoard)) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "Detected board change is not a single valid move; ending the match.");
                    return;
                }
                this->gs.detectMove(newBoard);
                RCLCPP_INFO(this->get_logger(), "Updated game FEN after detected move: %s",
                            this->gs.buildFEN().c_str());
            } else {
                RCLCPP_INFO(this->get_logger(), "No board change detected.");
            }
            std::string newFen = this->gs.buildFEN();

            // Step 4: ask engine for best move
            RCLCPP_INFO(this->get_logger(), "Sending position to Stockfish: %s", newFen.c_str());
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
            RCLCPP_INFO(this->get_logger(), "Stockfish move: %s to %s (%s).",
                        fromSquare.c_str(), toSquare.c_str(), moveTypeToString(type).c_str());

            // Apply the engine move before executing it physically.
            this->gs.move(fromTile, toTile,
                          (type == MoveType::PROMOTION || type == MoveType::PROMOTION_CAPTURE)
                              ? promotionPiece : ' ');
            RCLCPP_INFO(this->get_logger(), "Game FEN after engine move: %s",
                        this->gs.buildFEN().c_str());

            // Step 7: make the physical move
            RCLCPP_INFO(this->get_logger(), "Executing engine move %s to %s.",
                        fromSquare.c_str(), toSquare.c_str());
            if (!executeMove(fromTile, toTile, type)) {
                this->gs = backupState;
                RCLCPP_ERROR(this->get_logger(),
                             "Move execution failed. Inspect the physical board before continuing.");
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Engine move physically completed.");

            if (bestmove.size() > 4) {
                RCLCPP_WARN(this->get_logger(),
                            "Promotion to %c detected. Please set up the promoted piece on the board.",
                            promotionPiece);
            }

            if (!movej_camera_pos()) {
                RCLCPP_ERROR(this->get_logger(),
                             "Move completed, but could not move to camera position.");
                return;
            }
            robotAtCamera = true;
            RCLCPP_INFO(this->get_logger(), "Round complete; robot is at camera position.");

            if (this->gs.fen.halfMove >= 150) {
                RCLCPP_INFO(this->get_logger(), "Draw by the 75-move rule.");
                break;
            }
        }
    }
    RCLCPP_INFO(this->get_logger(), "Chess game ended.");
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

bool ChessRobotController::loadBoardCoordinates() {
    this->board_coordinates_.clear();
    const std::string centers = request("centers");
    if (centers.empty()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to retrieve tile centers from the latest image.");
        return false;
    }

    this->board_coordinates_ = pixelsToTCP(centers);
    return true;
}

bool ChessRobotController::getBoardTilePosition(
    const std::string& tileName, geometry_msgs::msg::Point& point) {
    if (tileName.length() != 2 ||
        tileName[0] < 'a' || tileName[0] > 'h' ||
        tileName[1] < '1' || tileName[1] > '8') {
        RCLCPP_ERROR(this->get_logger(), "Invalid tile '%s'. Use algebraic notation (a1-h8).",
                     tileName.c_str());
        return false;
    }

    const Tile tile = this->gs.AlgebraicToTile(tileName);
    point = this->board_coordinates_[static_cast<int>(tile)];
    return true;
}

bool ChessRobotController::moveToTileFromPrompt() {
    std::string tileName;
    std::cout << "Enter destination tile (a1-h8): " << std::flush;
    if (!(std::cin >> tileName)) {
        std::cin.clear();
        std::cin.ignore(10000, '\n');
        RCLCPP_WARN(this->get_logger(), "Could not read the destination tile.");
        return false;
    }

    if (!loadBoardCoordinates()) return false;

    geometry_msgs::msg::Point point;
    if (!getBoardTilePosition(tileName, point)) return false;

    RCLCPP_INFO(this->get_logger(), "Moving above tile %s.", tileName.c_str());
    if (!movel(point, GRIP_HEIGHT, DOWN_ORIENTATION)) {
        RCLCPP_ERROR(this->get_logger(), "Could not move above tile %s.", tileName.c_str());
        return false;
    }
    return true;
}

void ChessRobotController::requestBoardAndRefreshTiles() {
    const std::string board = request("board");
    if (board.empty()) return;

    RCLCPP_INFO(this->get_logger(), "FEN: %s", board.c_str());
    loadBoardCoordinates();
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

bool ChessRobotController::executeMove(Tile fromTile, Tile toTile, MoveType type){

    int from_idx = static_cast<int>(fromTile);
    int to_idx = static_cast<int>(toTile);
    geometry_msgs::msg::Point from_pt = board_coordinates_[from_idx];
    geometry_msgs::msg::Point to_pt   = board_coordinates_[to_idx];
    

    switch(type){
        case MoveType::NORMAL: {
            // Pick up and place
            if (!move_piece(from_pt, to_pt)) return false;
            break;
        }
        case MoveType::CAPTURE: {
            // Remove piece then place
            if (!move_piece(to_pt, getReservePos()) || !move_piece(from_pt, to_pt)) return false;
            break;
        }
        case MoveType::QCASTLE: {
            // Move king then rook from A8 (0) to D8 (3)
            if (!move_piece(from_pt, to_pt) ||
                !move_piece(board_coordinates_[0], board_coordinates_[3])) return false;
            break;
        }
        case MoveType::KCASTLE: {
            // Move king then rook from H8 (7) to F8 (5)
            if (!move_piece(from_pt, to_pt) ||
                !move_piece(board_coordinates_[7], board_coordinates_[5])) return false;
            break;
        }
        case MoveType::PROMOTION: {
            if (!move_piece(getReservePos(true), to_pt) ||
                !move_piece(from_pt, getReservePos(true))) return false;
            break;
        }
        case MoveType::PROMOTION_CAPTURE: {
            if (!move_piece(to_pt, getReservePos()) ||
                !move_piece(getReservePos(true), to_pt) ||
                !move_piece(from_pt, getReservePos(true))) return false;
            break;
        }
        case MoveType::EN_PASSANT_CAPTURE: {
            // Move pawn then remove behind
            if (!move_piece(from_pt, to_pt) ||
                !move_piece(board_coordinates_[static_cast<int>(toTile)-8], getReservePos())) return false;
            break;
        }
        default:
            RCLCPP_ERROR(this->get_logger(), "Unknown move type; refusing to execute.");
            return false;
    }

    return true;
}

void ChessRobotController::executeUserMove() {
    std::string from_str, to_str;

    std::cout << "Enter source (a1-h8 or 'res'): ";
    if (!(std::cin >> from_str)) {
        std::cin.clear();
        std::cin.ignore(10000, '\n');
        RCLCPP_WARN(this->get_logger(), "Could not read the source tile.");
        return;
    }
    std::cout << "Enter target (a1-h8 or 'res'): ";
    if (!(std::cin >> to_str)) {
        std::cin.clear();
        std::cin.ignore(10000, '\n');
        RCLCPP_WARN(this->get_logger(), "Could not read the target tile.");
        return;
    }

    if (!loadBoardCoordinates()) return;

    auto resolvePoint = [&](const std::string& value, geometry_msgs::msg::Point& point) {
        if (value == "res") {
            point = getReservePos();
            return true;
        }
        return getBoardTilePosition(value, point);
    };

    geometry_msgs::msg::Point from_pt;
    geometry_msgs::msg::Point to_pt;
    if (!resolvePoint(from_str, from_pt) || !resolvePoint(to_str, to_pt)) return;

    RCLCPP_INFO(this->get_logger(), "Moving piece from %s to %s...", from_str.c_str(), to_str.c_str());
    if (!move_piece(from_pt, to_pt) || !movel_home_pos()) {
        RCLCPP_ERROR(this->get_logger(), "User move execution failed.");
        return;
    }
}

bool ChessRobotController::set_gripper(int width, int force){
    std::string cmd = "python3 /home/mates/onlab/src/chess_robot/scripts/robot_script/gripper.py " 
                      "--width " + std::to_string(width*10) + " --force " + std::to_string(force*10);
    const int status = std::system(cmd.c_str());
    if (status != 0) {
        RCLCPP_ERROR(this->get_logger(),
                     "Gripper command failed (system status %d; target width %d mm, force %d N).",
                     status, width, force);
        return false;
    }
    return true;
}

bool ChessRobotController::movel(geometry_msgs::msg::Point pt, float height, std::string orientation) {

    std::string x = std::to_string(pt.x);
    std::string y = std::to_string(pt.y);
    std::string z = std::to_string(height);

    std::string script = "movel(p[" + x + ", " + y + ", " + z + orientation + ", a=0.5, v=0.2, r=0)\n";

    return executeScript(script);
}

bool ChessRobotController::movel_home_pos(){
    
    std::string x = std::to_string(HOME_POS.x);
    std::string y = std::to_string(HOME_POS.y);
    std::string z = std::to_string(HOME_POS.z);

    std::string script = "movel(p[" + x + ", " + y + ", " + z + DOWN_ORIENTATION + ", a=0.5, v=0.5, r=0)\n";

    return executeScript(script);
}

bool ChessRobotController::move_piece(geometry_msgs::msg::Point from_pt, geometry_msgs::msg::Point to_pt){

    // Hover above pickup
    if (!movel(from_pt, HOME_POS.z, DOWN_ORIENTATION)) return false;
    
    // Open to the configured width.
    if (!set_gripper(OPEN, FORCE)) return false;

    // Descend to piece
    if (!movel(from_pt, GRIP_HEIGHT, DOWN_ORIENTATION)) return false;
    
    // Close to the configured width, or stop at a detected piece.
    if (!set_gripper(CLOSE, FORCE)) return false;

    // Ascend with piece
    if (!movel(from_pt, HOME_POS.z, DOWN_ORIENTATION)) return false;

    // Hover above target
    if (!movel(to_pt, HOME_POS.z, DOWN_ORIENTATION)) return false;

    // Descend to drop
    if (!movel(to_pt, RELEASE_HEIGHT, DOWN_ORIENTATION)) return false;

    // OPEN GRIPPER to drop piece
    if (!set_gripper(OPEN, FORCE)) return false;

    // Ascend from target
    return movel(to_pt, HOME_POS.z, DOWN_ORIENTATION);
}

bool ChessRobotController::movej(geometry_msgs::msg::Point pt, float height, std::string orientation) {

    std::string x = std::to_string(pt.x);
    std::string y = std::to_string(pt.y);
    std::string z = std::to_string(height);

    std::string script = "movej(p[" + x + ", " + y + ", " + z + orientation + ", a=0.5, v=0.5, r=0)\n";

    return executeScript(script);
}
                                                                               
bool ChessRobotController::movej_camera_pos() {

    // Return home
    if (!movel(HOME_POS, HOME_POS.z, DOWN_ORIENTATION)) return false;

    // Move back camera
    return movej(CAMERA_POS, CAMERA_POS.z, CAMERA_ORIENTATION);

}

bool ChessRobotController::movej_home_pos() {
    return movej(HOME_POS, HOME_POS.z, DOWN_ORIENTATION);
}

std::string ChessRobotController::take_picture(){

    if (!movej_camera_pos()) return "";

    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::string board = request("board");

    if (!movej_home_pos()) return "";

    return board;

}




void ChessRobotController::runDebug(){

    RCLCPP_INFO(this->get_logger(), "Starting debug movement test...");

    enum class DebugRobotPosition {
        Unknown,
        AwayFromCamera,
        AtCamera
    };
    DebugRobotPosition robot_position = DebugRobotPosition::Unknown;

    int choice = -1;
    while (rclcpp::ok() && choice != 0) {
        std::cout << "\nSelect an action:\n"
                  << "1. Move to camera position (movej)\n"
                  << "2. Move to home position (movej)\n"
                  << "3. Move to home position (movel)\n"
                  << "4. Move to tile\n"
                  << "5. Take picture / request board\n"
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

        if (robot_position != DebugRobotPosition::AwayFromCamera &&
            choice != 0 && choice != 2 && choice != 5 &&
            !(robot_position == DebugRobotPosition::AtCamera && choice == 12)) {
            if (robot_position == DebugRobotPosition::AtCamera) {
                RCLCPP_WARN(this->get_logger(),
                            "At camera position; only request board, start chess game, return home with movej, or exit is allowed.");
            } else {
                RCLCPP_WARN(this->get_logger(),
                            "Robot position is unknown; return home with movej before using other commands.");
            }
            continue;
        }

        switch (choice) {
            case 1:
                robot_position = DebugRobotPosition::Unknown;
                if (movej_camera_pos()) {
                    robot_position = DebugRobotPosition::AtCamera;
                }
                break;
            case 2:
                robot_position = DebugRobotPosition::Unknown;
                if (movej_home_pos()) {
                    robot_position = DebugRobotPosition::AwayFromCamera;
                }
                break;
            case 3:
                robot_position = DebugRobotPosition::Unknown;
                if (movel_home_pos()) {
                    robot_position = DebugRobotPosition::AwayFromCamera;
                }
                break;
            case 4:
                robot_position = DebugRobotPosition::Unknown;
                if (moveToTileFromPrompt()) {
                    robot_position = DebugRobotPosition::AwayFromCamera;
                }
                break;
            case 5:
                requestBoardAndRefreshTiles();
                break;
            case 6:
                set_gripper(OPEN,FORCE);
                break;
            case 7:
                set_gripper(CLOSE, FORCE);
                break;
            case 8:
            {
                if (!loadBoardCoordinates()) break;
                robot_position = DebugRobotPosition::Unknown;
                if (move_piece(board_coordinates_[0], board_coordinates_[63])) {
                    robot_position = DebugRobotPosition::AwayFromCamera;
                }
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
            case 12: {
                const bool startAtCamera =
                    robot_position == DebugRobotPosition::AtCamera;
                robot_position = DebugRobotPosition::Unknown;
                run_chess_game(startAtCamera);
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
