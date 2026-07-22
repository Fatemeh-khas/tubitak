// =============================================================================
// Problem.cpp — Implementation of the Problem class and the .dat parser
// =============================================================================
#include "acoalns/Problem.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <ios>
#include <map>
#include <ostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace acoalns {
namespace {

// -----------------------------------------------------------------------------
// String helpers (kept local — the parser is the only consumer).
// -----------------------------------------------------------------------------
std::string trim(const std::string& s) {
    auto a = s.begin();
    auto b = s.end();
    while (a != b && std::isspace(static_cast<unsigned char>(*a))) ++a;
    while (a != b && std::isspace(static_cast<unsigned char>(*(b - 1)))) --b;
    return std::string(a, b);
}

std::string strip_comment(const std::string& s) {
    auto pos = s.find('#');
    return pos == std::string::npos ? s : s.substr(0, pos);
}

bool is_blank(const std::string& s) {
    for (char c : s)
        if (!std::isspace(static_cast<unsigned char>(c))) return false;
    return true;
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    return s;
}

// Throws ParseError with line context.
[[noreturn]] void die(const std::string& origin, int line_no,
                      const std::string& msg) {
    std::ostringstream oss;
    oss << origin << ":" << line_no << ": " << msg;
    throw ParseError(oss.str());
}

}  // namespace

// =============================================================================
// Parser — implemented as a private friend class so it can populate Problem
// directly without exposing setters.
// =============================================================================
class Parser {
public:
    Parser(std::istream& in, const std::string& origin, Problem& p)
        : in_(in), origin_(origin), p_(p) {}

    void run();

private:
    // ---- Section dispatch -------------------------------------------------
    void parse_section(const std::string& tag);
    void parse_meta();
    void parse_depot();
    void parse_pickup_nodes();
    void parse_delivery_nodes();
    void parse_box_types();
    void parse_r_matrix();
    void parse_vehicle_types();
    void parse_fleet();
    void parse_dist_or_time_matrix(std::vector<double>& target,
                                   int expected_dim,
                                   const char* section_name);

    // ---- Low-level line handling -----------------------------------------
    bool next_data_line(std::string& out);   // returns false at EOF/section end
    bool peek_section();                     // true if next line is "[..]"
    void put_back(const std::string& line);

    // ---- Helpers ---------------------------------------------------------
    Stage parse_stage_word(const std::string& w, int line_no);

    // ---- State -----------------------------------------------------------
    std::istream&     in_;
    std::string       origin_;
    Problem&          p_;
    int               line_no_      = 0;
    bool              meta_seen_    = false;
    std::string       lookahead_;
    bool              has_lookahead_ = false;
};

// -----------------------------------------------------------------------------
// next_data_line: returns the next non-blank, non-comment line. If the line
// is a [SECTION] tag we put it back and return false so the caller knows the
// current section is over.
// -----------------------------------------------------------------------------
bool Parser::next_data_line(std::string& out) {
    while (true) {
        std::string line;
        if (has_lookahead_) {
            line = std::move(lookahead_);
            has_lookahead_ = false;
        } else {
            if (!std::getline(in_, line)) return false;
            ++line_no_;
        }
        std::string body = trim(strip_comment(line));
        if (is_blank(body)) continue;
        if (!body.empty() && body.front() == '[') {
            // Section header — push back and tell caller to stop.
            lookahead_      = body;
            has_lookahead_  = true;
            return false;
        }
        out = body;
        return true;
    }
}

bool Parser::peek_section() {
    if (has_lookahead_) {
        return !lookahead_.empty() && lookahead_.front() == '[';
    }
    return false;
}

void Parser::put_back(const std::string& line) {
    lookahead_      = line;
    has_lookahead_  = true;
}

Stage Parser::parse_stage_word(const std::string& w, int line_no) {
    std::string lw = lower(w);
    if (lw == "pickup")   return Stage::Pickup;
    if (lw == "delivery") return Stage::Delivery;
    die(origin_, line_no, "expected stage 'pickup' or 'delivery', got '" + w + "'");
}

// -----------------------------------------------------------------------------
// run: top-level driver. Reads a sequence of [SECTION] blocks.
// -----------------------------------------------------------------------------
void Parser::run() {
    std::string line;
    while (true) {
        if (has_lookahead_) {
            line = std::move(lookahead_);
            has_lookahead_ = false;
        } else {
            if (!std::getline(in_, line)) break;
            ++line_no_;
        }
        std::string body = trim(strip_comment(line));
        if (is_blank(body)) continue;
        if (body.front() != '[' || body.back() != ']') {
            die(origin_, line_no_,
                "expected a section header [TAG], got '" + body + "'");
        }
        std::string tag = body.substr(1, body.size() - 2);
        parse_section(tag);
    }
    if (!meta_seen_) die(origin_, line_no_, "[META] section is required");
}

void Parser::parse_section(const std::string& tag) {
    std::string T = lower(tag);
    if (T == "meta")            { parse_meta();            meta_seen_ = true; }
    else if (T == "depot")          parse_depot();
    else if (T == "pickup_nodes")   parse_pickup_nodes();
    else if (T == "delivery_nodes") parse_delivery_nodes();
    else if (T == "box_types")      parse_box_types();
    else if (T == "r_matrix")       parse_r_matrix();
    else if (T == "vehicle_types")  parse_vehicle_types();
    else if (T == "fleet")          parse_fleet();
    else if (T == "distance_matrix_pickup") {
        parse_dist_or_time_matrix(p_.explicit_dist_pickup_,
                                  1 + p_.n_pickup_, "DISTANCE_MATRIX_PICKUP");
        p_.has_explicit_pickup_ = true;
    }
    else if (T == "time_matrix_pickup") {
        parse_dist_or_time_matrix(p_.explicit_time_pickup_,
                                  1 + p_.n_pickup_, "TIME_MATRIX_PICKUP");
        p_.has_explicit_pickup_ = true;
    }
    else if (T == "distance_matrix_delivery") {
        parse_dist_or_time_matrix(p_.explicit_dist_delivery_,
                                  1 + p_.n_delivery_, "DISTANCE_MATRIX_DELIVERY");
        p_.has_explicit_delivery_ = true;
    }
    else if (T == "time_matrix_delivery") {
        parse_dist_or_time_matrix(p_.explicit_time_delivery_,
                                  1 + p_.n_delivery_, "TIME_MATRIX_DELIVERY");
        p_.has_explicit_delivery_ = true;
    }
    else die(origin_, line_no_, "unknown section [" + tag + "]");
}

// Parse N x N matrix of doubles laid out row-by-row in plain text.
void Parser::parse_dist_or_time_matrix(std::vector<double>& target,
                                       int expected_dim,
                                       const char* section_name) {
    if (expected_dim <= 0)
        die(origin_, line_no_, std::string("[") + section_name +
            "] requires n_pickup / n_delivery defined first in [META]");

    target.assign(expected_dim * expected_dim, 0.0);
    int row = 0;
    std::string body;
    while (next_data_line(body)) {
        if (row >= expected_dim)
            die(origin_, line_no_, std::string("[") + section_name +
                "] has more rows than expected (" + std::to_string(expected_dim) +
                ")");
        std::istringstream iss(body);
        for (int col = 0; col < expected_dim; ++col) {
            double v;
            if (!(iss >> v))
                die(origin_, line_no_, std::string("[") + section_name +
                    "] row " + std::to_string(row) + " has fewer than " +
                    std::to_string(expected_dim) + " values");
            target[row * expected_dim + col] = v;
        }
        ++row;
    }
    if (row != expected_dim)
        die(origin_, line_no_, std::string("[") + section_name +
            "] expected " + std::to_string(expected_dim) + " rows, got " +
            std::to_string(row));
}

// -----------------------------------------------------------------------------
// [META]   key = value lines
// -----------------------------------------------------------------------------
void Parser::parse_meta() {
    std::string body;
    while (next_data_line(body)) {
        auto eq = body.find('=');
        if (eq == std::string::npos)
            die(origin_, line_no_, "[META] expects key = value, got '" + body + "'");
        std::string key = trim(body.substr(0, eq));
        std::string val = trim(body.substr(eq + 1));
        std::string K = lower(key);
        try {
            if (K == "name")             p_.name_           = val;
            else if (K == "n_pickup")    p_.n_pickup_       = std::stoi(val);
            else if (K == "n_delivery")  p_.n_delivery_     = std::stoi(val);
            else if (K == "t_pickup_max") p_.T_pickup_max_  = std::stod(val);
            else if (K == "t_delivery_max") p_.T_delivery_max_ = std::stod(val);
            else if (K == "tau")         p_.tau_            = std::stod(val);
            else if (K == "speed")       p_.speed_          = std::stod(val);
            // n_box_types / n_vehicle_types are advisory; we infer from sections
            else if (K == "n_box_types" || K == "n_vehicle_types") { /* ignore */ }
            else die(origin_, line_no_, "unknown [META] key '" + key + "'");
        } catch (const std::exception& e) {
            die(origin_, line_no_, std::string("bad [META] value: ") + e.what());
        }
    }
    if (p_.n_pickup_   <= 0) die(origin_, line_no_, "n_pickup must be > 0");
    if (p_.n_delivery_ <= 0) die(origin_, line_no_, "n_delivery must be > 0");
    if (p_.speed_      <= 0) die(origin_, line_no_, "speed must be > 0");
}

// -----------------------------------------------------------------------------
// Helper: read one node-formatted line into a Node.
// Format: id  x  y  service_time  a  b
// -----------------------------------------------------------------------------
static Node parse_node_line(const std::string& body, Stage s,
                            const std::string& origin, int line_no) {
    std::istringstream iss(body);
    Node n;
    n.stage = s;
    if (!(iss >> n.id >> n.pos.x >> n.pos.y >> n.service_time >> n.a >> n.b)) {
        die(origin, line_no, "expected: id x y service_time a b");
    }
    if (n.a > n.b)
        die(origin, line_no, "time window has a > b");
    return n;
}

void Parser::parse_depot() {
    std::string body;
    bool got = false;
    while (next_data_line(body)) {
        if (got) die(origin_, line_no_, "[DEPOT] expects exactly one line");
        Node n = parse_node_line(body, Stage::Pickup, origin_, line_no_);
        if (n.id != 0) die(origin_, line_no_, "depot id must be 0");
        // Ensure nodes_ has a slot for the depot at index 0.
        if (p_.nodes_.empty()) p_.nodes_.resize(1);
        p_.nodes_[0] = n;
        got = true;
    }
    if (!got) die(origin_, line_no_, "[DEPOT] section is empty");
}

void Parser::parse_pickup_nodes() {
    if (p_.nodes_.empty()) p_.nodes_.resize(1);    // depot placeholder
    p_.nodes_.resize(1 + p_.n_pickup_ + p_.n_delivery_);
    std::string body;
    int seen = 0;
    while (next_data_line(body)) {
        Node n = parse_node_line(body, Stage::Pickup, origin_, line_no_);
        if (n.id < 1 || n.id > p_.n_pickup_)
            die(origin_, line_no_, "pickup id out of range");
        p_.nodes_[n.id] = n;
        ++seen;
    }
    if (seen != p_.n_pickup_)
        die(origin_, line_no_, "[PICKUP_NODES] expected " +
            std::to_string(p_.n_pickup_) + ", got " + std::to_string(seen));
}

void Parser::parse_delivery_nodes() {
    if (p_.nodes_.empty()) p_.nodes_.resize(1);
    p_.nodes_.resize(1 + p_.n_pickup_ + p_.n_delivery_);
    std::string body;
    int seen = 0;
    int lo = 1 + p_.n_pickup_;
    int hi = lo + p_.n_delivery_ - 1;
    while (next_data_line(body)) {
        Node n = parse_node_line(body, Stage::Delivery, origin_, line_no_);
        if (n.id < lo || n.id > hi)
            die(origin_, line_no_, "delivery id out of range [" +
                std::to_string(lo) + ".." + std::to_string(hi) + "]");
        p_.nodes_[n.id] = n;
        ++seen;
    }
    if (seen != p_.n_delivery_)
        die(origin_, line_no_, "[DELIVERY_NODES] expected " +
            std::to_string(p_.n_delivery_) + ", got " + std::to_string(seen));
}

// -----------------------------------------------------------------------------
// [BOX_TYPES]    id  L  W  H  weight  fragile
// -----------------------------------------------------------------------------
void Parser::parse_box_types() {
    std::string body;
    while (next_data_line(body)) {
        std::istringstream iss(body);
        BoxType b;
        int frag_int = 0;
        if (!(iss >> b.id >> b.L >> b.W >> b.H >> b.weight >> frag_int))
            die(origin_, line_no_, "expected: id L W H weight fragile");
        if (b.L <= 0 || b.W <= 0 || b.H <= 0)
            die(origin_, line_no_, "box dimensions must be positive");
        if (b.weight <= 0)
            die(origin_, line_no_, "box weight must be positive");
        b.fragile = (frag_int != 0);
        p_.box_types_.push_back(b);
    }
}

// -----------------------------------------------------------------------------
// [R_MATRIX]   pickup_id  delivery_id  box_type_id  count
// Unrolled into individual Item records.
// -----------------------------------------------------------------------------
void Parser::parse_r_matrix() {
    std::string body;
    int next_item_id = 0;
    while (next_data_line(body)) {
        std::istringstream iss(body);
        int pid, did, btype, count;
        if (!(iss >> pid >> did >> btype >> count))
            die(origin_, line_no_, "expected: pickup_id delivery_id box_type count");
        if (pid < 1 || pid > p_.n_pickup_)
            die(origin_, line_no_, "pickup_id out of range");
        if (did < 1 + p_.n_pickup_ || did > p_.n_pickup_ + p_.n_delivery_)
            die(origin_, line_no_, "delivery_id out of range");
        // Find box-type index by id.
        int bt_index = -1;
        for (size_t i = 0; i < p_.box_types_.size(); ++i)
            if (p_.box_types_[i].id == btype) { bt_index = static_cast<int>(i); break; }
        if (bt_index < 0)
            die(origin_, line_no_, "unknown box_type id " + std::to_string(btype));
        if (count <= 0)
            die(origin_, line_no_, "R_MATRIX count must be > 0");
        for (int k = 0; k < count; ++k) {
            Item it;
            it.id        = next_item_id++;
            it.box_type  = bt_index;
            it.from_node = pid;
            it.to_node   = did;
            p_.items_.push_back(it);
        }
    }
}

// -----------------------------------------------------------------------------
// [VEHICLE_TYPES]   id  L_int  W_int  H_int  Q  f_cost  v_cost
// -----------------------------------------------------------------------------
void Parser::parse_vehicle_types() {
    std::string body;
    while (next_data_line(body)) {
        std::istringstream iss(body);
        VehicleType v;
        if (!(iss >> v.id >> v.L_int >> v.W_int >> v.H_int >>
                     v.Q >> v.f_cost >> v.v_cost))
            die(origin_, line_no_, "expected: id L W H Q f_cost v_cost");
        if (v.L_int <= 0 || v.W_int <= 0 || v.H_int <= 0)
            die(origin_, line_no_, "vehicle dimensions must be positive");
        if (v.Q <= 0)
            die(origin_, line_no_, "vehicle capacity must be positive");
        p_.vehicle_types_.push_back(v);
    }
}

// -----------------------------------------------------------------------------
// [FLEET]   stage  vtype  count
// Concrete Vehicle records are produced; ids are sequential per-stage.
// -----------------------------------------------------------------------------
void Parser::parse_fleet() {
    std::string body;
    int next_vehicle_id = 0;
    while (next_data_line(body)) {
        std::istringstream iss(body);
        std::string stage_word;
        int vtype, count;
        if (!(iss >> stage_word >> vtype >> count))
            die(origin_, line_no_, "expected: stage vtype count");
        Stage s = parse_stage_word(stage_word, line_no_);
        // Find vehicle-type index.
        int vt_index = -1;
        for (size_t i = 0; i < p_.vehicle_types_.size(); ++i)
            if (p_.vehicle_types_[i].id == vtype) { vt_index = static_cast<int>(i); break; }
        if (vt_index < 0)
            die(origin_, line_no_, "unknown vehicle type id " + std::to_string(vtype));
        if (count <= 0)
            die(origin_, line_no_, "FLEET count must be > 0");
        FleetEntry fe;
        fe.stage   = s;
        fe.type_id = vt_index;
        fe.count   = count;
        p_.fleet_entries_.push_back(fe);
        for (int k = 0; k < count; ++k) {
            Vehicle v;
            v.id      = next_vehicle_id++;
            v.stage   = s;
            v.type_id = vt_index;
            p_.fleet_.push_back(v);
        }
    }
}

// =============================================================================
// Problem: public surface
// =============================================================================

Problem Problem::load(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw ParseError("cannot open '" + path + "'");
    return parse(f, path);
}

Problem Problem::parse(std::istream& in, const std::string& origin) {
    Problem p;
    Parser parser(in, origin, p);
    parser.run();
    p.validate_after_parse();
    p.precompute_matrices();
    return p;
}

const BoxType& Problem::box_type_by_id(int id) const {
    for (const auto& b : box_types_) if (b.id == id) return b;
    throw std::out_of_range("box_type id " + std::to_string(id));
}

const VehicleType& Problem::vehicle_type_by_id(int id) const {
    for (const auto& v : vehicle_types_) if (v.id == id) return v;
    throw std::out_of_range("vehicle_type id " + std::to_string(id));
}

void Problem::validate_after_parse() {
    const int N = n_nodes();
    if (static_cast<int>(nodes_.size()) != N)
        throw ParseError("missing node entries: have " +
                         std::to_string(nodes_.size()) + ", expected " +
                         std::to_string(N));
    // Every node must have a valid id matching its slot.
    for (int i = 0; i < N; ++i) {
        if (nodes_[i].id != i)
            throw ParseError("node slot " + std::to_string(i) +
                             " has id " + std::to_string(nodes_[i].id));
    }
    if (box_types_.empty())     throw ParseError("[BOX_TYPES] is empty");
    if (vehicle_types_.empty()) throw ParseError("[VEHICLE_TYPES] is empty");
    if (fleet_.empty())         throw ParseError("[FLEET] is empty");
    if (items_.empty())         throw ParseError("[R_MATRIX] yields zero items");

    // Every pickup node must be source of at least one item; every delivery
    // node must be a destination of at least one item.
    std::vector<int> picked_at(N, 0), delivered_at(N, 0);
    for (const auto& it : items_) {
        ++picked_at[it.from_node];
        ++delivered_at[it.to_node];
    }
    for (int i = 1; i <= n_pickup_; ++i)
        if (picked_at[i] == 0)
            throw ParseError("pickup node " + std::to_string(i) +
                             " has no items in [R_MATRIX]");
    for (int i = 1 + n_pickup_; i < N; ++i)
        if (delivered_at[i] == 0)
            throw ParseError("delivery node " + std::to_string(i) +
                             " has no items in [R_MATRIX]");
}

void Problem::precompute_matrices() {
    const int N = n_nodes();
    dist_.assign(N * N, 0.0);
    time_.assign(N * N, 0.0);

    // Step 1: compute Euclidean values everywhere as a default. Explicit
    // matrices will overwrite the relevant submatrices in step 2.
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            if (i == j) continue;
            const double dx = nodes_[i].pos.x - nodes_[j].pos.x;
            const double dy = nodes_[i].pos.y - nodes_[j].pos.y;
            const double d  = std::sqrt(dx * dx + dy * dy);
            dist_[idx(i, j)] = d;
            time_[idx(i, j)] = d / speed_;
        }
    }

    // Step 2a: copy explicit pickup sub-matrix if provided.
    // Sub-matrix indexing: 0 = depot, 1..nP = pickup nodes (same as global ids).
    if (has_explicit_pickup_) {
        const int nP = n_pickup_;
        const int dim = 1 + nP;
        if (!explicit_dist_pickup_.empty()) {
            for (int r = 0; r < dim; ++r)
                for (int c = 0; c < dim; ++c)
                    dist_[idx(r, c)] = explicit_dist_pickup_[r * dim + c];
        }
        if (!explicit_time_pickup_.empty()) {
            for (int r = 0; r < dim; ++r)
                for (int c = 0; c < dim; ++c)
                    time_[idx(r, c)] = explicit_time_pickup_[r * dim + c];
        }
    }

    // Step 2b: copy explicit delivery sub-matrix if provided.
    // Sub-matrix indexing: 0 = depot, 1..nD = delivery nodes.
    // Map sub-row 0 -> global 0 (depot); sub-row k>=1 -> global (n_pickup_ + k).
    if (has_explicit_delivery_) {
        const int nD = n_delivery_;
        const int dim = 1 + nD;
        auto map_global = [&](int sub) {
            return (sub == 0) ? 0 : (n_pickup_ + sub);
        };
        if (!explicit_dist_delivery_.empty()) {
            for (int r = 0; r < dim; ++r)
                for (int c = 0; c < dim; ++c) {
                    const int gi = map_global(r);
                    const int gj = map_global(c);
                    dist_[idx(gi, gj)] = explicit_dist_delivery_[r * dim + c];
                }
        }
        if (!explicit_time_delivery_.empty()) {
            for (int r = 0; r < dim; ++r)
                for (int c = 0; c < dim; ++c) {
                    const int gi = map_global(r);
                    const int gj = map_global(c);
                    time_[idx(gi, gj)] = explicit_time_delivery_[r * dim + c];
                }
        }
    }

    // Per-node aggregates: walk the unrolled item list once.
    weight_at_.assign(N, 0.0);
    volume_at_.assign(N, 0.0);
    items_at_.assign(N, {});
    pickups_for_delivery_.assign(N, {});

    for (size_t k = 0; k < items_.size(); ++k) {
        const auto& it  = items_[k];
        const auto& bt  = box_types_[it.box_type];
        const double w  = bt.weight;
        const double v  = bt.L * bt.W * bt.H;
        // Pickup side (from_node)
        weight_at_[it.from_node] += w;
        volume_at_[it.from_node] += v;
        items_at_[it.from_node].push_back(static_cast<int>(k));
        // Delivery side (to_node)
        weight_at_[it.to_node]   += w;
        volume_at_[it.to_node]   += v;
        items_at_[it.to_node].push_back(static_cast<int>(k));
    }

    // pickups_for_delivery_[d] = unique sorted list of pickup ids that have
    // any item destined to delivery d.
    for (const auto& it : items_)
        pickups_for_delivery_[it.to_node].push_back(it.from_node);
    for (auto& v : pickups_for_delivery_) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    }
}

// -----------------------------------------------------------------------------
// Diagnostics
// -----------------------------------------------------------------------------
void Problem::print_summary(std::ostream& os) const {
    os << "=== Problem '" << name_ << "' ===\n";
    os << "  pickup nodes   : " << n_pickup_   << "\n";
    os << "  delivery nodes : " << n_delivery_ << "\n";
    os << "  total nodes    : " << n_nodes()   << "\n";
    os << "  box types      : " << box_types_.size() << "\n";
    os << "  vehicle types  : " << vehicle_types_.size() << "\n";
    os << "  fleet (total)  : " << fleet_.size() << " vehicles\n";
    int n_pickup_v = 0, n_delivery_v = 0;
    for (const auto& v : fleet_) (v.stage == Stage::Pickup ? n_pickup_v : n_delivery_v)++;
    os << "    pickup       : " << n_pickup_v   << "\n";
    os << "    delivery     : " << n_delivery_v << "\n";
    os << "  items (boxes)  : " << items_.size() << "\n";
    os << "  T_pickup_max   : " << T_pickup_max_   << "\n";
    os << "  T_delivery_max : " << T_delivery_max_ << "\n";
    os << "  tau            : " << tau_   << "\n";
    os << "  speed          : " << speed_ << "\n";

    double total_weight = 0.0, total_volume = 0.0;
    for (const auto& it : items_) {
        const auto& bt = box_types_[it.box_type];
        total_weight += bt.weight;
        total_volume += bt.L * bt.W * bt.H;
    }
    os << "  total cargo    : " << std::fixed << std::setprecision(2)
       << total_weight << " weight, " << total_volume << " volume\n";

    os << std::resetiosflags(std::ios::fixed);
}

void Problem::dump(std::ostream& os) const {
    os << "[META]\n";
    os << "name = "             << name_           << "\n";
    os << "n_pickup = "         << n_pickup_       << "\n";
    os << "n_delivery = "       << n_delivery_     << "\n";
    os << "n_box_types = "      << box_types_.size()     << "\n";
    os << "n_vehicle_types = "  << vehicle_types_.size() << "\n";
    os << "T_pickup_max = "     << T_pickup_max_   << "\n";
    os << "T_delivery_max = "   << T_delivery_max_ << "\n";
    os << "tau = "              << tau_            << "\n";
    os << "speed = "            << speed_          << "\n";

    auto emit_node = [&](const Node& n) {
        os << n.id << "  " << n.pos.x << "  " << n.pos.y
           << "  " << n.service_time << "  " << n.a << "  " << n.b << "\n";
    };

    os << "\n[DEPOT]\n";
    emit_node(nodes_[0]);

    os << "\n[PICKUP_NODES]\n";
    for (int i = 1; i <= n_pickup_; ++i) emit_node(nodes_[i]);

    os << "\n[DELIVERY_NODES]\n";
    for (int i = 1 + n_pickup_; i < n_nodes(); ++i) emit_node(nodes_[i]);

    os << "\n[BOX_TYPES]\n";
    for (const auto& b : box_types_)
        os << b.id << "  " << b.L << "  " << b.W << "  " << b.H
           << "  " << b.weight << "  " << (b.fragile ? 1 : 0) << "\n";

    os << "\n[R_MATRIX]\n";
    // Re-aggregate items into (p, d, btype) -> count rows.
    std::map<std::tuple<int,int,int>, int> agg;
    for (const auto& it : items_) {
        const int btype_id = box_types_[it.box_type].id;
        ++agg[{it.from_node, it.to_node, btype_id}];
    }
    for (const auto& [k, v] : agg) {
        const auto& [p, d, b] = k;
        os << p << "  " << d << "  " << b << "  " << v << "\n";
    }

    os << "\n[VEHICLE_TYPES]\n";
    for (const auto& v : vehicle_types_)
        os << v.id << "  " << v.L_int << "  " << v.W_int << "  " << v.H_int
           << "  " << v.Q << "  " << v.f_cost << "  " << v.v_cost << "\n";

    os << "\n[FLEET]\n";
    for (const auto& fe : fleet_entries_) {
        const int vtype_id = vehicle_types_[fe.type_id].id;
        os << to_string(fe.stage) << "  " << vtype_id
           << "  " << fe.count << "\n";
    }
}

}  // namespace acoalns
