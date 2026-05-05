#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

constexpr int kRows = 6;
constexpr int kCols = 7;
constexpr int kXWin = 1;
constexpr int kDraw = 0;
constexpr int kOWin = -1;
constexpr int kOngoing = 2;
constexpr int kInf = 1000000000;
constexpr int kWinScore = 1000000; // A large score to represent a winning position in heuristic evaluation.
constexpr int kDefaultDepthLimit = 8;

struct SearchResult {
    int best_move = -1;
    int value = kDraw;
    long long minimax_nodes = 0;
    long long alphabeta_nodes = 0;
    long long ordered_alphabeta_nodes = 0;
};

struct Board {
    char current_player = 'X';
    std::vector<std::string> grid;

    bool loadFromFile(const std::string& input_path) {
        std::ifstream fin(input_path);
        if (!fin) {
            return false;
        }

        fin >> current_player;
        grid.assign(kRows, std::string());
        for (int row = 0; row < kRows; ++row) {
            fin >> grid[row];
        }
        return true;
    }

    std::vector<int> getLegalMoves() const {
        std::vector<int> moves;
        for (int col = 0; col < kCols; ++col) {
            if (grid[0][col] == '.') {
                moves.push_back(col);
            }
        }
        return moves;
    }

    Board applyMove(int col) const {
        Board next = *this;
        for (int row = kRows - 1; row >= 0; --row) {
            if (next.grid[row][col] == '.') {
                next.grid[row][col] = current_player;
                next.current_player = (current_player == 'X' ? 'O' : 'X');
                return next;
            }
        }
        return next;
    }

    bool isFull() const {
        for (int col = 0; col < kCols; ++col) {
            if (grid[0][col] == '.') {
                return false;
            }
        }
        return true;
    }
};

bool hasConnectFour(const Board& board, char piece) {
    const int dr[4] = {1, 0, 1, 1};
    const int dc[4] = {0, 1, 1, -1};

    for (int row = 0; row < kRows; ++row) {
        for (int col = 0; col < kCols; ++col) {
            if (board.grid[row][col] != piece) {
                continue;
            }
            for (int dir = 0; dir < 4; ++dir) {
                bool ok = true;
                for (int step = 1; step < 4; ++step) {
                    const int nr = row + dr[dir] * step;
                    const int nc = col + dc[dir] * step;
                    if (nr < 0 || nr >= kRows || nc < 0 || nc >= kCols ||
                        board.grid[nr][nc] != piece) {
                        ok = false;
                        break;
                    }
                }
                if (ok) {
                    return true;
                }
            }
        }
    }
    return false;
}

int evaluateTerminal(const Board& board) {
    if (hasConnectFour(board, 'X')) {
        return kXWin;
    }
    if (hasConnectFour(board, 'O')) {
        return kOWin;
    }
    if (board.isFull()) {
        return kDraw;
    }
    return kOngoing;
}

bool isLegalMove(const Board& board, int col) {
    return col >= 0 && col < kCols && board.grid[0][col] == '.';
}

Board makeEmptyBoard() {
    Board board;
    board.current_player = 'X';
    board.grid.assign(kRows, std::string(kCols, '.'));
    return board;
}

int terminalToSearchScore(int terminal_value, int depth_remaining) {
    if (terminal_value == kXWin) {
        return kWinScore + depth_remaining;
    }
    if (terminal_value == kOWin) {
        return -kWinScore - depth_remaining;
    }
    return kDraw;
}

int scoreWindow(int x_count, int o_count) {
    if (x_count > 0 && o_count > 0) {
        return 0;
    }

    const int weights[5] = {0, 2, 12, 80, kWinScore};
    if (x_count > 0) {
        return weights[x_count];
    }
    if (o_count > 0) {
        return -weights[o_count];
    }
    return 0;
}

int evaluateHeuristic(const Board& board) {
    const int terminal_value = evaluateTerminal(board);
    if (terminal_value != kOngoing) {
        return terminalToSearchScore(terminal_value, 0);
    }

    int score = 0;
    for (int row = 0; row < kRows; ++row) {
        if (board.grid[row][kCols / 2] == 'X') {
            score += 4;
        } else if (board.grid[row][kCols / 2] == 'O') {
            score -= 4;
        }
    }

    const int dr[4] = {1, 0, 1, 1};
    const int dc[4] = {0, 1, 1, -1};
    for (int row = 0; row < kRows; ++row) {
        for (int col = 0; col < kCols; ++col) {
            for (int dir = 0; dir < 4; ++dir) {
                int x_count = 0;
                int o_count = 0;
                bool inside = true;
                for (int step = 0; step < 4; ++step) {
                    const int nr = row + dr[dir] * step;
                    const int nc = col + dc[dir] * step;
                    if (nr < 0 || nr >= kRows || nc < 0 || nc >= kCols) {
                        inside = false;
                        break;
                    }
                    if (board.grid[nr][nc] == 'X') {
                        ++x_count;
                    } else if (board.grid[nr][nc] == 'O') {
                        ++o_count;
                    }
                }
                if (inside) {
                    score += scoreWindow(x_count, o_count);
                }
            }
        }
    }
    return score;
}

bool currentPlayerHasImmediateWin(const Board& board) {
    const int win_value = (board.current_player == 'X') ? kXWin : kOWin;
    for (int move : board.getLegalMoves()) {
        if (evaluateTerminal(board.applyMove(move)) == win_value) {
            return true;
        }
    }
    return false;
}

std::vector<int> getOrderedMoves(const Board& board) {
    struct ScoredMove {
        int move;
        int score;
        int center_bonus;
    };

    std::vector<ScoredMove> scored_moves;
    for (int move : board.getLegalMoves()) {
        const Board next = board.applyMove(move);
        int score = evaluateHeuristic(next);
        if (evaluateTerminal(next) == kOngoing &&
            currentPlayerHasImmediateWin(next)) {
            if (board.current_player == 'X') {
                score -= kWinScore / 2;
            } else {
                score += kWinScore / 2;
            }
        }
        scored_moves.push_back(
            {move, score, kCols / 2 - std::abs(kCols / 2 - move)});
    }

    std::sort(scored_moves.begin(), scored_moves.end(),
              [&](const ScoredMove& lhs, const ScoredMove& rhs) {
                  if (lhs.score != rhs.score) {
                      return board.current_player == 'X' ? lhs.score > rhs.score
                                                         : lhs.score < rhs.score;
                  }
                  if (lhs.center_bonus != rhs.center_bonus) {
                      return lhs.center_bonus > rhs.center_bonus;
                  }
                  return lhs.move < rhs.move;
              });

    std::vector<int> moves;
    for (const ScoredMove& scored_move : scored_moves) {
        moves.push_back(scored_move.move);
    }
    return moves;
}

int minimaxValue(const Board& board, long long& nodes) {
    ++nodes;

    const int terminal_value = evaluateTerminal(board);
    if (terminal_value != kOngoing) {
        return terminal_value;
    }

    const std::vector<int> moves = board.getLegalMoves();
    int value = (board.current_player == 'X')
                    ? std::numeric_limits<int>::min()
                    : std::numeric_limits<int>::max();

    for (int move : moves) {
        const int child_value = minimaxValue(board.applyMove(move), nodes);
        if (board.current_player == 'X') {
            if (child_value > value) {
                value = child_value;
            }
        } else {
            if (child_value < value) {
                value = child_value;
            }
        }
    }
    return value;
}

int alphaBetaValue(const Board& board, int alpha, int beta, long long& nodes) {
    ++nodes;

    const int terminal_value = evaluateTerminal(board);
    if (terminal_value != kOngoing) {
        return terminal_value;
    }

    const std::vector<int> moves = board.getLegalMoves();
    int value = (board.current_player == 'X')
                    ? std::numeric_limits<int>::min()
                    : std::numeric_limits<int>::max();

    for (int move : moves) {
        const int child_value =
            alphaBetaValue(board.applyMove(move), alpha, beta, nodes);

        if (board.current_player == 'X') {
            if (child_value > value) {
                value = child_value;
            }
            if (value > alpha) {
                alpha = value;
            }
        } else {
            if (child_value < value) {
                value = child_value;
            }
            if (value < beta) {
                beta = value;
            }
        }

        if (alpha >= beta) {
            break;
        }
    }
    return value;
}

int orderedAlphaBetaValue(const Board& board, int alpha, int beta,
                          long long& nodes) {
    ++nodes;

    const int terminal_value = evaluateTerminal(board);
    if (terminal_value != kOngoing) {
        return terminal_value;
    }

    const std::vector<int> moves = getOrderedMoves(board);
    int value = (board.current_player == 'X') ? -kInf : kInf;

    for (int move : moves) {
        const int child_value =
            orderedAlphaBetaValue(board.applyMove(move), alpha, beta, nodes);

        if (board.current_player == 'X') {
            value = std::max(value, child_value);
            alpha = std::max(alpha, value);
        } else {
            value = std::min(value, child_value);
            beta = std::min(beta, value);
        }

        if (alpha >= beta) {
            break;
        }
    }
    return value;
}

int depthLimitedAlphaBetaValue(const Board& board, int depth_remaining,
                               int alpha, int beta, long long& nodes) {
    ++nodes;

    const int terminal_value = evaluateTerminal(board);
    if (terminal_value != kOngoing) {
        return terminalToSearchScore(terminal_value, depth_remaining);
    }
    if (depth_remaining == 0) {
        return evaluateHeuristic(board);
    }

    const std::vector<int> moves = getOrderedMoves(board);
    int value = (board.current_player == 'X') ? -kInf : kInf;

    for (int move : moves) {
        const int child_value = depthLimitedAlphaBetaValue(
            board.applyMove(move), depth_remaining - 1, alpha, beta, nodes);

        if (board.current_player == 'X') {
            value = std::max(value, child_value);
            alpha = std::max(alpha, value);
        } else {
            value = std::min(value, child_value);
            beta = std::min(beta, value);
        }

        if (alpha >= beta) {
            break;
        }
    }
    return value;
}

SearchResult solveWithMinimax(const Board& board) {
    SearchResult result;
    const std::vector<int> moves = board.getLegalMoves();

    result.value = (board.current_player == 'X')
                       ? std::numeric_limits<int>::min()
                       : std::numeric_limits<int>::max();

    for (int move : moves) {
        const int child_value =
            minimaxValue(board.applyMove(move), result.minimax_nodes);

        const bool is_better =
            (board.current_player == 'X' && child_value > result.value) ||
            (board.current_player == 'O' && child_value < result.value);
        if (result.best_move == -1 || is_better) {
            result.best_move = move;
            result.value = child_value;
        }
    }
    return result;
}

SearchResult solveWithAlphaBeta(const Board& board) {
    SearchResult result;
    const std::vector<int> moves = board.getLegalMoves();

    int alpha = std::numeric_limits<int>::min();
    int beta = std::numeric_limits<int>::max();
    result.value = (board.current_player == 'X') ? alpha : beta;

    for (int move : moves) {
        const int child_value = alphaBetaValue(
            board.applyMove(move), alpha, beta, result.alphabeta_nodes);

        const bool is_better =
            (board.current_player == 'X' && child_value > result.value) ||
            (board.current_player == 'O' && child_value < result.value);
        if (result.best_move == -1 || is_better) {
            result.best_move = move;
            result.value = child_value;
        }

        if (board.current_player == 'X') {
            if (child_value > alpha) {
                alpha = child_value;
            }
        } else {
            if (child_value < beta) {
                beta = child_value;
            }
        }
    }
    return result;
}

SearchResult solveWithOrderedAlphaBeta(const Board& board) {
    SearchResult result;
    const std::vector<int> moves = board.getLegalMoves();

    int alpha = -kInf;
    int beta = kInf;
    result.value = (board.current_player == 'X') ? alpha : beta;

    for (int move : moves) {
        const int child_value = orderedAlphaBetaValue(
            board.applyMove(move), alpha, beta, result.ordered_alphabeta_nodes);

        const bool is_better =
            (board.current_player == 'X' && child_value > result.value) ||
            (board.current_player == 'O' && child_value < result.value);
        if (result.best_move == -1 || is_better) {
            result.best_move = move;
            result.value = child_value;
        }

        if (board.current_player == 'X') {
            alpha = std::max(alpha, child_value);
        } else {
            beta = std::min(beta, child_value);
        }
    }
    return result;
}

SearchResult solveWithDepthLimitedAlphaBeta(const Board& board, int depth_limit) {
    SearchResult result;
    const std::vector<int> moves = board.getLegalMoves();

    int alpha = -kInf;
    int beta = kInf;
    result.value = (board.current_player == 'X') ? alpha : beta;

    for (int move : moves) {
        const int child_value = depthLimitedAlphaBetaValue(
            board.applyMove(move), depth_limit - 1, alpha, beta,
            result.alphabeta_nodes);

        const bool is_better =
            (board.current_player == 'X' && child_value > result.value) ||
            (board.current_player == 'O' && child_value < result.value);
        if (result.best_move == -1 || is_better) {
            result.best_move = move;
            result.value = child_value;
        }

        if (board.current_player == 'X') {
            alpha = std::max(alpha, child_value);
        } else {
            beta = std::min(beta, child_value);
        }
    }
    return result;
}

std::string valueToString(int value) {
    if (value == kXWin) {
        return "X_WIN";
    }
    if (value == kOWin) {
        return "O_WIN";
    }
    return "DRAW";
}

bool writeAnswer(const std::string& output_path, const SearchResult& result) {
    std::ofstream fout(output_path);
    if (!fout) {
        return false;
    }

    fout << result.best_move << '\n';
    fout << valueToString(result.value) << '\n';
    fout << result.minimax_nodes << ' ' << result.alphabeta_nodes << '\n';
    return true;
}

bool parseInteger(const std::string& text, int& value) {
    try {
        std::size_t pos = 0;
        const int parsed = std::stoi(text, &pos);
        if (pos != text.size()) {
            return false;
        }
        value = parsed;
        return true;
    } catch (...) {
        return false;
    }
}

std::string heuristicScoreSummary(int score) {
    if (score >= kWinScore) {
        return "X_WIN";
    }
    if (score <= -kWinScore) {
        return "O_WIN";
    }
    return "HEURISTIC";
}

void printBoard(const Board& board, std::ostream& out) {
    out << "  0 1 2 3 4 5 6\n";
    for (int row = 0; row < kRows; ++row) {
        out << row << ' ';
        for (int col = 0; col < kCols; ++col) {
            out << board.grid[row][col];
            if (col + 1 < kCols) {
                out << ' ';
            }
        }
        out << '\n';
    }
}

void printGameResult(int terminal_value) {
    if (terminal_value == kXWin) {
        std::cout << "Game over: X wins.\n";
    } else if (terminal_value == kOWin) {
        std::cout << "Game over: O wins.\n";
    } else {
        std::cout << "Game over: draw.\n";
    }
}

void printUsage(const char* program) {
    std::cerr << "Usage:\n";
    std::cerr << "  " << program << " <input_file> <output_file>\n";
    std::cerr << "  " << program << " --ordered-report <input_file>\n";
    std::cerr << "  " << program << " --depth <input_file> <depth>\n";
    std::cerr << "  " << program << " --play [X|O] [depth]\n";
}

int runStandardSolver(const std::string& input_path,
                      const std::string& output_path) {
    Board board;
    if (!board.loadFromFile(input_path)) {
        std::cerr << "Failed to read input file: " << input_path << '\n';
        return 1;
    }

    SearchResult minimax_result = solveWithMinimax(board);
    SearchResult alphabeta_result = solveWithAlphaBeta(board);

    if (minimax_result.best_move != alphabeta_result.best_move ||
        minimax_result.value != alphabeta_result.value) {
        std::cerr << "Search result mismatch between minimax and alpha-beta.\n";
        return 1;
    }

    SearchResult final_result;
    final_result.best_move = minimax_result.best_move;
    final_result.value = minimax_result.value;
    final_result.minimax_nodes = minimax_result.minimax_nodes;
    final_result.alphabeta_nodes = alphabeta_result.alphabeta_nodes;

    if (!writeAnswer(output_path, final_result)) {
        std::cerr << "Failed to write output file: " << output_path << '\n';
        return 1;
    }
    return 0;
}

int runOrderedReport(const std::string& input_path) {
    Board board;
    if (!board.loadFromFile(input_path)) {
        std::cerr << "Failed to read input file: " << input_path << '\n';
        return 1;
    }

    const SearchResult plain = solveWithAlphaBeta(board);
    const SearchResult ordered = solveWithOrderedAlphaBeta(board);
    if (plain.best_move != ordered.best_move || plain.value != ordered.value) {
        std::cerr << "Search result mismatch between plain and ordered alpha-beta.\n";
        return 1;
    }

    std::cout << ordered.best_move << ' ' << valueToString(ordered.value) << ' '
              << plain.alphabeta_nodes << ' '
              << ordered.ordered_alphabeta_nodes << '\n';
    return 0;
}

int runDepthMode(const std::string& input_path, const std::string& depth_text) {
    int depth_limit = 0;
    if (!parseInteger(depth_text, depth_limit) || depth_limit <= 0) {
        std::cerr << "Depth must be a positive integer.\n";
        return 1;
    }

    Board board;
    if (!board.loadFromFile(input_path)) {
        std::cerr << "Failed to read input file: " << input_path << '\n';
        return 1;
    }

    const SearchResult result = solveWithDepthLimitedAlphaBeta(board, depth_limit);
    std::cout << "best_move " << result.best_move << '\n';
    std::cout << "score " << result.value << '\n';
    std::cout << "summary " << heuristicScoreSummary(result.value) << '\n';
    std::cout << "nodes " << result.alphabeta_nodes << '\n';
    return 0;
}

int runInteractiveGame(int argc, char* argv[]) {
    char human_piece = 'O';
    int depth_limit = kDefaultDepthLimit;

    if (argc >= 3) {
        const std::string piece_text = argv[2];
        if (piece_text.size() != 1 ||
            (piece_text[0] != 'X' && piece_text[0] != 'O')) {
            std::cerr << "Human piece must be X or O.\n";
            return 1;
        }
        human_piece = piece_text[0];
    }
    if (argc >= 4 &&
        (!parseInteger(argv[3], depth_limit) || depth_limit <= 0)) {
        std::cerr << "Depth must be a positive integer.\n";
        return 1;
    }

    Board board = makeEmptyBoard();
    std::cout << "Human: " << human_piece
              << ", AI: " << (human_piece == 'X' ? 'O' : 'X')
              << ", depth: " << depth_limit << "\n";

    while (true) {
        printBoard(board, std::cout);
        const int terminal_value = evaluateTerminal(board);
        if (terminal_value != kOngoing) {
            printGameResult(terminal_value);
            return 0;
        }

        if (board.current_player == human_piece) {
            std::cout << "Your move (0-6, q to quit): ";
            std::string line;
            if (!std::getline(std::cin, line)) {
                return 0;
            }
            if (line == "q" || line == "Q") {
                return 0;
            }

            int move = -1;
            if (!parseInteger(line, move) || !isLegalMove(board, move)) {
                std::cout << "Invalid move.\n";
                continue;
            }
            board = board.applyMove(move);
        } else {
            const SearchResult ai_result =
                solveWithDepthLimitedAlphaBeta(board, depth_limit);
            if (ai_result.best_move == -1) {
                std::cout << "AI has no legal move.\n";
                return 0;
            }
            std::cout << "AI (" << board.current_player << ") plays column "
                      << ai_result.best_move << " [score " << ai_result.value
                      << ", nodes " << ai_result.alphabeta_nodes << "]\n";
            board = board.applyMove(ai_result.best_move);
        }
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc >= 2 && std::string(argv[1]) == "--play") {
        return runInteractiveGame(argc, argv);
    }
    if (argc == 3 && std::string(argv[1]) == "--ordered-report") {
        return runOrderedReport(argv[2]);
    }
    if (argc == 4 && std::string(argv[1]) == "--depth") {
        return runDepthMode(argv[2], argv[3]);
    }
    if (argc == 3) {
        return runStandardSolver(argv[1], argv[2]);
    }

    printUsage(argv[0]);
    return 1;
}
