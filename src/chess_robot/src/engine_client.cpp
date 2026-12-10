#include "engine_client.h"

#include <cerrno>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>

using std::string;



EngineClient::EngineClient(string ip, int port_num) : IP(ip), port(port_num), sock(-1){
    
    sock = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in serv_addr;
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(this->port);

    if(inet_pton(AF_INET, this->IP.c_str(), &serv_addr.sin_addr)<=0){
        std::cout << "Invalid IP" << std::endl;
        return;
    }

    if(::connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0){
        std::cout << "Connection failed. Error: " << strerror(errno) << std::endl;
        ::close(sock);
        sock = -1;
        return;
    }

    sendCommand("uci");
    waitForResponse("uciok");
}

EngineClient::~EngineClient(){
    if(sock != -1){
        sendCommand("quit");
        ::close(sock);
    }
}

void EngineClient::sendCommand(string command){
    if (sock == -1) return;
    command += "\n";
    size_t sent = 0;
    while (sent < command.length()) {
        ssize_t result = send(sock, command.c_str() + sent, command.length() - sent, MSG_NOSIGNAL);
        if (result < 0 && errno == EINTR) continue;
        if (result <= 0) {
            ::close(sock);
            sock = -1;
            return;
        }
        sent += static_cast<size_t>(result);
    }
}



string EngineClient::readLine(){
    if (sock == -1) return "";

    string response;
    char c;
    while (true) {
        ssize_t result = ::recv(sock, &c, 1, 0);
        if (result < 0 && errno == EINTR) continue;
        if (result <= 0) {
            ::close(sock);
            sock = -1;
            break;
        }
        if(c == '\n') break;
        if(c == '\r') continue;
        response += c;
    }

    return response;
}

void EngineClient::waitForResponse(string expected){
    while (sock != -1) {
        string line = readLine();
        if (line.empty() || line.find(expected) != string::npos) return;
    }
}

bool EngineClient::setElo(int elo) {
    if (sock == -1) return false;

    // Standard UCI commands to limit strength and set target Elo
    std::string elo_config = "setoption name UCI_LimitStrength value true\n"
                             "setoption name UCI_Elo value " + std::to_string(elo) + "\n";

    sendCommand(elo_config);
    sendCommand("isready");
    if (sock == -1) return false;

    waitForResponse("readyok");
    if (sock == -1) {
        std::cerr << "Stockfish connection closed before readyok." << std::endl;
        return false;
    }

    std::cout << "Stockfish successfully applied Elo " << elo << " and is ready." << std::endl;
    return true;
}


