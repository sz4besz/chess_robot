
#include "game_state.h"

#include <array>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <string>
#include <iostream>



using std::string;

static string startingPos = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR";

// Game state handling 


GameState::GameState(){
    reset();
}

void GameState::reset(){
    FENtoBoard(startingPos);
    fen.pos = startingPos;
    fen.activeColor = 'w';
    fen.castling = updateCastling();
    fen.enPassant = "-";
    fen.halfMove = 0;
    fen.fullMove = 1;
}

// Getters and setters
void GameState::setPiece(Tile tile, Piece piece){
    int idx = tileToIndex(tile);
    if (idx < 0 || idx >= 64) return;
    board[idx] = piece;
}

Piece GameState::getPieceAtTile(Tile tile){
    int idx = tileToIndex(tile);
    if (idx < 0 || idx >= 64) return Piece();
    return board[idx];
}

Piece GameState::getPieceAtIndex(int idx){
    if (idx < 0 || idx >= 64) return Piece();
    return board[idx];
} 

// Algebraic notation builder
string GameState::tileToAlgebraic(Tile t){
    int idx = static_cast<int>(t);
    // 0 is a8, so we start the count at 'a' and '8'
    char file = ('a' + idx % 8);
    char rank = ('8' - idx/8);
    return string(1, file) + string(1, rank);
}

Tile GameState::AlgebraicToTile(string alg){

    // (8 - alg[1]): rank
    // rank * 8: starting tile of rank
    // alg[0] - 'a': file
    // Added up they are a number 0-63, corresponding to 
    // the tiles idx
    return indexToTile(( '8' - alg[1] ) * 8 + alg[0] - 'a');

}


// FEN possition builder
string GameState::boardToFEN(){
    string fen = "" ;
    for(int i =0; i<64; i++){
        fen += getPieceAtIndex(i).FENsymbol;
        if(i % 8 == 7 && i != 63) fen += "/";
    }

    string numberedFen = "";
    int cnt = 0;
    for(char c: fen){
        if(c=='-'){
            cnt++;
        }
        else{
            if(cnt > 0){
                numberedFen += std::to_string(cnt);
                cnt=0;
            }
            numberedFen += c;
        }
    }
    if (cnt > 0) numberedFen += std::to_string(cnt);

    return numberedFen;
    
}

// Set board
void GameState::FENtoBoard(string fen){

    for(int i = 0; i<64; i++){
        setPiece(indexToTile(i),Piece());
    }

    int idx = 0;
    for(char c: fen){
        if(c == '/') continue;
        else if (std::isdigit(c)){
            // Skip empty tiles
            idx+= (c - '0');
        }
        else{
            setPiece(indexToTile(idx),Piece(c));
            idx++;
        }
    }
}

void GameState::applyMove(Tile fromTile, Tile toTile){
    Piece fromPiece = getPieceAtTile(fromTile);
    fromPiece.moved = true;
    setPiece(toTile, fromPiece);
    setPiece(fromTile, Piece());
}

void GameState::move(Tile fromTile, Tile toTile, char promotion){
    
    Piece fromPiece = getPieceAtTile(fromTile);
    Piece toPiece = getPieceAtTile(toTile);
    int diff = static_cast<int>(fromTile) - static_cast<int>(toTile);
    string ep = "-";

    // Clock logic
    // Half clock: resets after pawn move or capture
    if(fromPiece.type == PAWN || toPiece.type != NONE){
        fen.halfMove = 0;
    } else{
        fen.halfMove++;
    }

    // Full clock: increments after blacks turn
    if(fen.activeColor == "b") fen.fullMove++; 



    // If move was a castle: the king has moved 2 tiles
    // Queen side castle: diff is 2
    if(fromPiece.type == KING && diff == 2){
        // king moves to C1 or C8 (White/Black)
        applyMove(fromTile, toTile);

        // rook moves to D1 or D8 (White/Black)
        Tile rookFrom = fromPiece.color == WHITE ? Tile::A1 : Tile::A8;
        Tile rookTo = fromPiece.color == WHITE ? Tile::D1 : Tile::D8;

        applyMove(rookFrom, rookTo);
    }

    // Queen side castle: diff is -2
    else if(fromPiece.type == KING && diff == -2){
        // king moves to G1 or G8 (White/Black)
        applyMove(fromTile, toTile);

        // rook moves to F1 or F8 (White/Black)
        Tile rookFrom = fromPiece.color == WHITE ? Tile::H1 : Tile::H8;
        Tile rookTo = fromPiece.color == WHITE ? Tile::F1 : Tile::F8;

        applyMove(rookFrom, rookTo);
    }
    //  En passant: diff is +-16 (two rows of 8)
    else if(fromPiece.type==PAWN && std::abs(diff) == 16){
        applyMove(fromTile, toTile);
        // set the en passsant flag, its behind the pawn (1 row of 8)
        int epIndex = static_cast<int>(fromTile) + (fromPiece.color == WHITE ? -8: 8);
        ep = tileToAlgebraic(indexToTile(epIndex));
    }
    // If pawn captures with en passsant, the other pawn isnt removed aautomatically 
    // En passant when pawn moves diagonally to an empty tile
    else if(fromPiece.type == PAWN && diff % 8 != 0 && getPieceAtTile(toTile).type == NONE){
        applyMove(fromTile, toTile);
        int captured = static_cast<int>(toTile) + (fromPiece.color == WHITE ? 8 : -8);
        setPiece(indexToTile(captured), Piece());
    }
    // Normal move
    else{ applyMove(fromTile,toTile); }

    // Promotion handling
    Piece pawn = getPieceAtTile(toTile);
    if(pawn.type == PAWN){
        int idx = static_cast<int>(toTile);
        if(idx <= 7 || idx >=56){
            Color c = pawn.color;
            if(promotion == ' ') promotion = 'q';
            promotion = c == WHITE ? std::toupper(promotion) : std::tolower(promotion);
            Piece promoted(promotion);
            promoted.moved =true;
            setPiece(toTile, promoted);
        }
    }

    fen.activeColor = fen.activeColor == "w" ? "b": "w"; // Toggle
    fen.castling = updateCastling();
    fen.pos = boardToFEN();
    fen.enPassant = ep;
    
}

MoveType GameState::getMoveType(Tile fromTile, Tile toTile){
    
    Piece fromPiece = getPieceAtTile(fromTile);
    Piece toPiece = getPieceAtTile(toTile);
    int diff = static_cast<int>(fromTile) - static_cast<int>(toTile);
    
    // If move was a castle: the king has moved 2 tiles
    
    // Queen side castle: diff is 2
    if(fromPiece.type == KING && diff == 2){
        return QCASTLE;
    }
    // King side castle: diff is -2
    if(fromPiece.type == KING && diff == -2){
        return KCASTLE;
    }

    // Promotion captures must be classified before ordinary captures.
    if(fromPiece.type == PAWN){
        int idx = static_cast<int>(toTile);
        if(idx <= 7 || idx >= 56){
            return toPiece.type != NONE ? PROMOTION_CAPTURE : PROMOTION;
        }

        // En passant moves diagonally to an empty destination.
        if(diff % 8 != 0 && toPiece.type == NONE){
            return EN_PASSANT_CAPTURE;
        }
    }

    // Capture is when a piece is moved on top of another
    if (toPiece.type != NONE) return CAPTURE;

    // Normal move is when a piece moves to an empty tile
    return NORMAL;
    
    
}

string GameState::updateCastling(){
    string rights = "";

    // Tiles the kings and rooks start on
    // Get the pieces that stand on them
    Piece wKing = getPieceAtTile(Tile::E1);
    Piece bKing = getPieceAtTile(Tile::E8);
    // white/black king/queen rooks
    Piece wkRook = getPieceAtTile(Tile::H1);
    Piece wqRook = getPieceAtTile(Tile::A1);
    Piece bkRook = getPieceAtTile(Tile::H8);
    Piece bqRook = getPieceAtTile(Tile::A8);
    
    // Checks if rooks havent been captured or moved, and if king hasnt moved
    // Rights are added in this strict order
    if(wKing.color == WHITE && wKing.type == KING && !wKing.moved)
    {
        if(wkRook.color==WHITE && wkRook.type == ROOK && !wkRook.moved) rights += "K";
        if(wqRook.color==WHITE && wqRook.type == ROOK && !wqRook.moved) rights += "Q";
    }
    if(bKing.color == BLACK && bKing.type == KING && !bKing.moved)
    {
        if(bkRook.color==BLACK && bkRook.type == ROOK && !bkRook.moved) rights += "k";
        if(bqRook.color==BLACK && bqRook.type == ROOK && !bqRook.moved) rights += "q";
    }
    
    // return "-" if no rights remain
    return rights == "" ? "-" : rights;

}

void GameState::detectMove(string newPos){
    
    GameState detected;
    detected.FENtoBoard(newPos);
    
    Tile from = Tile::OFF_BOARD;
    Tile to = Tile::OFF_BOARD;

    char promotion = ' ';

    for(int i = 0; i<64; i++){

        Piece oldp = this->getPieceAtIndex(i);
        Piece newp = detected.getPieceAtIndex(i);
    
        // Look for changes
        // From tile: was a piece, now NONE
        // To tile: was a black piece or empty, now WHITE
        if(oldp.FENsymbol != newp.FENsymbol){
            
            // From tile
            if(oldp.color == WHITE && oldp.type != NONE){
                // Prioritize Kings over Rooks for better castling handling
                // During castles, there are two from and to tiles
                // if from is off board, this is the first we found
                if(oldp.type == KING || from == Tile::OFF_BOARD ){
                    from = indexToTile(i);
                }
            }

            // To tile
            if(newp.color == WHITE && newp.type != NONE){
                // Same logic, during castless the primary mover is the king
                if(newp.type == KING || to == Tile::OFF_BOARD){
                    to = indexToTile(i);
                    promotion = newp.FENsymbol;
                }
            }
        }
    }

    move(from,to, promotion);

}

bool GameState::isMoveValid(const std::string& newPos) {
    GameState next;
    next.FENtoBoard(newPos);

    int diff = 0, wOut = 0, wIn = 0, bOut = 0, bIn = 0, kOut = 0, rOut = 0;
    // Count how many tiles changed 
    for (int i = 0; i < 64; ++i) {
        Piece a = getPieceAtIndex(i);
        Piece b = next.getPieceAtIndex(i);
        if (a.FENsymbol == b.FENsymbol) continue;
        diff++;

        if (a.type != NONE) {
            (a.color == WHITE ? wOut : bOut)++;
            if (a.color == WHITE && a.type == KING) kOut++;
            if (a.color == WHITE && a.type == ROOK) rOut++;
        }
        if (b.type != NONE) (b.color == WHITE ? wIn : bIn)++;
    }

    // black piece appeared out of nowhere
    if (bIn > 0) return false;
    // normal move, capture, or promotion
    if (diff == 2 && wOut == 1 && wIn == 1) return true;
    // en passant
    if (diff == 3 && wOut == 1 && wIn == 1 && bOut == 1) return true;
    // castle
    if (diff == 4 && wOut == 2 && wIn == 2 && bOut == 0 &&
        kOut == 1 && rOut == 1) return true;
    // everything else is illegal
    return false;
}

string GameState::buildFEN(){
        return fen.pos + " " + fen.activeColor + " " + fen.castling + " " 
        + fen.enPassant + " " + std::to_string(fen.halfMove) + " " + std::to_string(fen.fullMove);
    }

std::string GameState::getBoard(){
    return this->fen.pos;
}




void runTests() {
    GameState gs;
    int passed = 0;
    int total = 0;

    auto assertState = [&](const string& title, const string& expectedBoard, const string& expectedFull) {
        total++;
        string actualBoard = gs.boardToFEN();
        string actualFull = gs.buildFEN();
        bool boardMatch = (actualBoard == expectedBoard);
        bool fullMatch = (actualFull == expectedFull);

        std::cout << "[" << (boardMatch && fullMatch ? "PASS" : "FAIL") << "] " << title << "\n";
        if (!boardMatch) {
            std::cout << "   Board Mismatch!\n   Exp: " << expectedBoard << "\n   Act: " << actualBoard << "\n";
        }
        if (!fullMatch) {
            std::cout << "   Full FEN Mismatch!\n   Exp: " << expectedFull << "\n   Act: " << actualFull << "\n";
        }
        if (boardMatch && fullMatch) passed++;
    };

    auto assertBool = [&](const string& title, bool actual, bool expected) {
        total++;
        bool ok = (actual == expected);
        std::cout << "[" << (ok ? "PASS" : "FAIL") << "] " << title << "\n";
        if (!ok) {
            std::cout << "   Exp: " << (expected ? "true" : "false")
                      << " | Act: " << (actual ? "true" : "false") << "\n";
        } else {
            passed++;
        }
    };

    auto assertMoveType = [&](const string& title, Tile from, Tile to, MoveType expected) {
        total++;
        MoveType actual = gs.getMoveType(from, to);
        bool ok = (actual == expected);
        std::cout << "[" << (ok ? "PASS" : "FAIL") << "] " << title << "\n";
        if (!ok) {
            std::cout << "   MoveType Mismatch! Exp: " << expected << " | Act: " << actual << "\n";
        } else {
            passed++;
        }
    };

    std::cout << "====================================================\n";
    std::cout << "                CHESS LOGIC VERIFICATION            \n";
    std::cout << "====================================================\n\n";

    // --- 1. COORDINATE CONVERSIONS ---
    assertBool("01: Algebraic <-> Tile (corners & center)",
               gs.tileToAlgebraic(Tile::A8) == "a8" && gs.AlgebraicToTile("a8") == Tile::A8 &&
               gs.tileToAlgebraic(Tile::H8) == "h8" && gs.AlgebraicToTile("h8") == Tile::H8 &&
               gs.tileToAlgebraic(Tile::A1) == "a1" && gs.AlgebraicToTile("a1") == Tile::A1 &&
               gs.tileToAlgebraic(Tile::H1) == "h1" && gs.AlgebraicToTile("h1") == Tile::H1 &&
               gs.tileToAlgebraic(Tile::E4) == "e4" && gs.AlgebraicToTile("e4") == Tile::E4,
               true);

    // --- 2. STARTING POSITION & BASIC MOVES ---
    gs.reset();
    assertState("02: Starting Position",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1");

    gs.move(Tile::E2, Tile::E4);
    assertState("03: White Pawn Double Push e2-e4 (EP target)",
                "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR",
                "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 1");

    gs.move(Tile::D7, Tile::D5);
    assertState("04: Black Pawn Double Push d7-d5 (EP target & fullMove++)",
                "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR",
                "rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq d6 0 2");

    gs.move(Tile::E4, Tile::D5);
    assertState("05: Standard Capture e4xd5 (halfMove reset)",
                "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR",
                "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2");

    gs.move(Tile::G8, Tile::F6);
    assertState("06: Quiet Piece Move g8-f6 (halfMove++ & fullMove++)",
                "rnbqkb1r/ppp1pppp/5n2/3P4/8/8/PPPP1PPP/RNBQKBNR",
                "rnbqkb1r/ppp1pppp/5n2/3P4/8/8/PPPP1PPP/RNBQKBNR w KQkq - 1 3");

    // --- 3. ALL 4 CASTLING MOVES ---
    gs.reset();
    gs.setPiece(Tile::F1, Piece()); gs.setPiece(Tile::G1, Piece());
    gs.move(Tile::E1, Tile::G1);
    assertState("07: White Kingside Castle",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQ1RK1",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQ1RK1 b kq - 1 1");

    gs.reset();
    gs.setPiece(Tile::B1, Piece()); gs.setPiece(Tile::C1, Piece()); gs.setPiece(Tile::D1, Piece());
    gs.move(Tile::E1, Tile::C1);
    assertState("08: White Queenside Castle",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/2KR1BNR",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/2KR1BNR b kq - 1 1");

    gs.reset();
    gs.setPiece(Tile::F8, Piece()); gs.setPiece(Tile::G8, Piece());
    gs.fen.activeColor = "b";
    gs.move(Tile::E8, Tile::G8);
    assertState("09: Black Kingside Castle",
                "rnbq1rk1/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
                "rnbq1rk1/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQ - 1 2");

    gs.reset();
    gs.setPiece(Tile::B8, Piece()); gs.setPiece(Tile::C8, Piece()); gs.setPiece(Tile::D8, Piece());
    gs.fen.activeColor = "b";
    gs.move(Tile::E8, Tile::C8);
    assertState("10: Black Queenside Castle",
                "2kr1bnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR",
                "2kr1bnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQ - 1 2");

    // --- 4. EN PASSANT (WHITE & BLACK) ---
    gs.reset();
    gs.FENtoBoard("8/8/8/3pP3/8/8/8/8");
    gs.fen.activeColor = "w";
    gs.fen.enPassant = "d6";
    gs.move(Tile::E5, Tile::D6);
    assertState("11: White EP Capture e5xd6",
                "8/8/3P4/8/8/8/8/8",
                "8/8/3P4/8/8/8/8/8 b - - 0 1");

    gs.reset();
    gs.FENtoBoard("8/8/8/8/4Pp2/8/8/8");
    gs.fen.activeColor = "b";
    gs.fen.enPassant = "e3";
    gs.move(Tile::F4, Tile::E3);
    assertState("12: Black EP Capture f4xe3",
                "8/8/8/8/8/4p3/8/8",
                "8/8/8/8/8/4p3/8/8 w - - 0 2");

    // --- 5. PROMOTIONS & PROMOTION CAPTURES ---
    gs.reset();
    gs.FENtoBoard("8/P7/8/8/8/8/8/8");
    gs.fen.activeColor = "w";
    gs.move(Tile::A7, Tile::A8); // default ' ' -> Queen
    assertState("13: White Default Promotion a7-a8=Q",
                "Q7/8/8/8/8/8/8/8",
                "Q7/8/8/8/8/8/8/8 b - - 0 1");

    gs.reset();
    gs.FENtoBoard("8/8/8/8/8/8/7p/8");
    gs.fen.activeColor = "b";
    gs.move(Tile::H2, Tile::H1, 'n');
    assertState("14: Black Underpromotion h2-h1=n",
                "8/8/8/8/8/8/8/7n",
                "8/8/8/8/8/8/8/7n w - - 0 2");

    gs.reset();
    gs.FENtoBoard("1r6/P7/8/8/8/8/8/8");
    gs.fen.activeColor = "w";
    gs.move(Tile::A7, Tile::B8, 'n');
    assertState("15: White Promotion Capture a7xb8=N",
                "1N6/8/8/8/8/8/8/8",
                "1N6/8/8/8/8/8/8/8 b - - 0 1");

    gs.reset();
    gs.FENtoBoard("4k3/8/8/8/8/8/1p6/R3K3");
    gs.fen.activeColor = "b";
    gs.move(Tile::B2, Tile::A1, 'q');
    assertState("16: Black Promotion Capture b2xa1=q",
                "4k3/8/8/8/8/8/8/q3K3",
                "4k3/8/8/8/8/8/8/q3K3 w - - 0 2");

    // --- 6. CASTLING RIGHTS LOSS (KING MOVE, ROOK MOVE & RETURN, ROOK CAPTURED) ---
    gs.reset();
    gs.setPiece(Tile::E2, Piece());
    gs.move(Tile::E1, Tile::E2);
    assertState("17: King Move (Rights Loss & halfMove++)",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPKPPP/RNBQ1BNR",
                "rnbqkbnr/pppppppp/8/8/8/8/PPPPKPPP/RNBQ1BNR b kq - 1 1");

    gs.reset();
    gs.FENtoBoard("r3k2r/8/8/8/8/8/8/R3K2R");
    gs.fen.castling = gs.updateCastling();
    gs.move(Tile::H1, Tile::H2); // White loses K
    gs.move(Tile::A8, Tile::A7); // Black loses q
    gs.move(Tile::H2, Tile::H1); // Rook returns to H1, K must remain lost
    assertState("18: Rook Move & Return (moved flag persists)",
                "4k2r/r7/8/8/8/8/8/R3K2R",
                "4k2r/r7/8/8/8/8/8/R3K2R b Qk - 3 2");

    gs.reset();
    gs.FENtoBoard("r3k2r/8/8/8/8/8/8/R3K2R");
    gs.setPiece(Tile::D4, Piece('B'));
    gs.fen.castling = gs.updateCastling();
    gs.move(Tile::D4, Tile::A8);
    assertState("19: Rook Captured (Rights Loss)",
                "B3k2r/8/8/8/8/8/8/R3K2R",
                "B3k2r/8/8/8/8/8/8/R3K2R b KQk - 0 1");

    // --- 7. ALL getMoveType() CLASSIFICATIONS (BOTH COLORS) ---
    gs.reset();
    assertMoveType("20: getMoveType NORMAL (white)", Tile::E2, Tile::E4, NORMAL);
    assertMoveType("21: getMoveType NORMAL (black)", Tile::E7, Tile::E5, NORMAL);

    gs.FENtoBoard("r3k2r/8/8/3pP3/4Pp2/8/1p6/R3K2R");
    assertMoveType("22: getMoveType CAPTURE (white)", Tile::E4, Tile::D5, CAPTURE);
    assertMoveType("23: getMoveType CAPTURE (black)", Tile::D5, Tile::E4, CAPTURE);
    assertMoveType("24: getMoveType EN_PASSANT_CAPTURE (white)", Tile::E5, Tile::D6, EN_PASSANT_CAPTURE);
    assertMoveType("25: getMoveType EN_PASSANT_CAPTURE (black)", Tile::F4, Tile::E3, EN_PASSANT_CAPTURE);
    assertMoveType("26: getMoveType KCASTLE (white)", Tile::E1, Tile::G1, KCASTLE);
    assertMoveType("27: getMoveType QCASTLE (white)", Tile::E1, Tile::C1, QCASTLE);
    assertMoveType("28: getMoveType KCASTLE (black)", Tile::E8, Tile::G8, KCASTLE);
    assertMoveType("29: getMoveType QCASTLE (black)", Tile::E8, Tile::C8, QCASTLE);
    assertMoveType("30: getMoveType PROMOTION_CAPTURE (black)", Tile::B2, Tile::A1, PROMOTION_CAPTURE);

    gs.FENtoBoard("1r6/P7/8/8/8/8/p7/4K3");
    assertMoveType("31: getMoveType PROMOTION (white)", Tile::A7, Tile::A8, PROMOTION);
    assertMoveType("32: getMoveType PROMOTION_CAPTURE (white)", Tile::A7, Tile::B8, PROMOTION_CAPTURE);
    assertMoveType("33: getMoveType PROMOTION (black)", Tile::A2, Tile::A1, PROMOTION);

    // --- 8. detectMove() TESTS (VISION -> STATE UPDATE) ---
    gs.reset();
    gs.detectMove("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR");
    assertState("34: detectMove Normal (e2-e4)",
                "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR",
                "rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq e3 0 1");

    gs.reset();
    gs.FENtoBoard("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR");
    gs.detectMove("rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR");
    assertState("35: detectMove Capture (e4xd5)",
                "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR",
                "rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1");

    gs.reset();
    gs.FENtoBoard("4k3/8/8/3pP3/8/8/8/4K3");
    gs.fen.enPassant = "d6";
    gs.detectMove("4k3/8/3P4/8/8/8/8/4K3");
    assertState("36: detectMove En Passant (e5xd6)",
                "4k3/8/3P4/8/8/8/8/4K3",
                "4k3/8/3P4/8/8/8/8/4K3 b - - 0 1");

    gs.reset();
    gs.FENtoBoard("r3k2r/8/8/8/8/8/8/R3K2R");
    gs.detectMove("r3k2r/8/8/8/8/8/8/R4RK1");
    assertState("37: detectMove White Kingside Castle",
                "r3k2r/8/8/8/8/8/8/R4RK1",
                "r3k2r/8/8/8/8/8/8/R4RK1 b kq - 1 1");

    gs.reset();
    gs.FENtoBoard("r3k2r/8/8/8/8/8/8/R3K2R");
    gs.detectMove("r3k2r/8/8/8/8/8/8/2KR3R");
    assertState("38: detectMove White Queenside Castle",
                "r3k2r/8/8/8/8/8/8/2KR3R",
                "r3k2r/8/8/8/8/8/8/2KR3R b kq - 1 1");

    gs.reset();
    gs.FENtoBoard("4k3/P7/8/8/8/8/8/4K3");
    gs.detectMove("N3k3/8/8/8/8/8/8/4K3");
    assertState("39: detectMove White Underpromotion (a7-a8=N)",
                "N3k3/8/8/8/8/8/8/4K3",
                "N3k3/8/8/8/8/8/8/4K3 b - - 0 1");

    gs.reset();
    gs.FENtoBoard("1r2k3/P7/8/8/8/8/8/4K3");
    gs.detectMove("1Q2k3/8/8/8/8/8/8/4K3");
    assertState("40: detectMove White Promotion Capture (a7xb8=Q)",
                "1Q2k3/8/8/8/8/8/8/4K3",
                "1Q2k3/8/8/8/8/8/8/4K3 b - - 0 1");

    // --- 9. isMoveValid() VALID CASES ---
    gs.reset();
    assertBool("41: isMoveValid Normal (e2-e4)",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR"), true);

    gs.FENtoBoard("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR");
    assertBool("42: isMoveValid Capture (e4xd5)",
               gs.isMoveValid("rnbqkbnr/ppp1pppp/8/3P4/8/8/PPPP1PPP/RNBQKBNR"), true);

    gs.FENtoBoard("4k3/8/8/3pP3/8/8/8/4K3");
    assertBool("43: isMoveValid En Passant (e5xd6)",
               gs.isMoveValid("4k3/8/3P4/8/8/8/8/4K3"), true);

    gs.FENtoBoard("1r2k3/P7/8/8/8/8/8/4K3");
    assertBool("44: isMoveValid Promotion (a7-a8=Q)",
               gs.isMoveValid("Qr2k3/8/8/8/8/8/8/4K3"), true);
    assertBool("45: isMoveValid Promotion Capture (a7xb8=N)",
               gs.isMoveValid("1N2k3/8/8/8/8/8/8/4K3"), true);

    gs.FENtoBoard("r3k2r/8/8/8/8/8/8/R3K2R");
    assertBool("46: isMoveValid White Kingside Castle",
               gs.isMoveValid("r3k2r/8/8/8/8/8/8/R4RK1"), true);
    assertBool("47: isMoveValid White Queenside Castle",
               gs.isMoveValid("r3k2r/8/8/8/8/8/8/2KR3R"), true);

    // --- 10. isMoveValid() INVALID / TAMPERING CASES ---
    gs.reset();
    assertBool("48: isMoveValid Reject No Change",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"), false);
    assertBool("49: isMoveValid Reject 2 White Pieces Moved (e2-e4 & d2-d4)",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/3PP3/8/PPP2PPP/RNBQKBNR"), false);
    assertBool("50: isMoveValid Reject 2 White Pieces Swapped (Nb1 <-> Bc1)",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RBNQKBNR"), false);
    assertBool("51: isMoveValid Reject Black Piece Moved (e7-e5)",
               gs.isMoveValid("rnbqkbnr/pppp1ppp/8/4p3/8/8/PPPPPPPP/RNBQKBNR"), false);
    assertBool("52: isMoveValid Reject 2 Black Pieces Swapped (nb8 <-> bc8)",
               gs.isMoveValid("rbnqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR"), false);
    assertBool("53: isMoveValid Reject White & Black Swapped (Pe2 <-> pe7)",
               gs.isMoveValid("rnbqkbnr/ppppPppp/8/8/8/8/PPPPpPPP/RNBQKBNR"), false);
    assertBool("54: isMoveValid Reject Single Piece Removed",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/8/8/PPPP1PPP/RNBQKBNR"), false);
    assertBool("55: isMoveValid Reject Extra Piece Added",
               gs.isMoveValid("rnbqkbnr/pppppppp/8/8/4P3/8/PPPPPPPP/RNBQKBNR"), false);

    // Lab scenario: valid move Qf3-b3 + CNN misclassification a1 R->P
    gs.FENtoBoard("r1bqkb1r/1ppp1ppp/p4n2/4n3/2B1P3/5Q2/PPP2PPP/RNB1K1NR");
    assertBool("56: isMoveValid Reject Move + Corner Misclassification (a1 R->P)",
               gs.isMoveValid("r1bqkb1r/1ppp1ppp/p4n2/4n3/2B1P3/1Q6/PPP2PPP/PNB1K1NR"), false);

    std::cout << "\n====================================================\n";
    std::cout << " FINAL VERDICT: " << passed << "/" << total << " PASSED\n";
    std::cout << "====================================================\n";
}