#include "ElapsedClock.h"
#include "Device.h"
#include "EstimateDesign.h"
#include "OutlineDesign.h"
#include "Tech.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

namespace
{

struct TestFailure
{
    std::string message;
};

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw TestFailure{message};
    }
}

enum class Direction
{
    left_to_right,
    right_to_left,
    top_to_bottom,
    bottom_to_top,
    northwest_to_southeast,
    southeast_to_northwest,
    southwest_to_northeast,
    northeast_to_southwest,
};

fpga::Coord directionVector(Direction direction)
{
    switch (direction) {
    case Direction::left_to_right: return {1, 0};
    case Direction::right_to_left: return {-1, 0};
    case Direction::top_to_bottom: return {0, 1};
    case Direction::bottom_to_top: return {0, -1};
    case Direction::northwest_to_southeast: return {1, 1};
    case Direction::southeast_to_northwest: return {-1, -1};
    case Direction::southwest_to_northeast: return {1, -1};
    case Direction::northeast_to_southwest: return {-1, 1};
    }
    return {};
}

float progress(const rtl::Inst& inst, Direction direction)
{
    fpga::Coord vector = directionVector(direction);
    return vector.x*inst.outline.x + vector.y*inst.outline.y;
}

struct PaintedTree
{
    int id = 0;
    Direction direction = Direction::left_to_right;
    std::vector<Referable<rtl::Inst>*> ordered_cells;
    std::vector<std::vector<Referable<rtl::Inst>*>> ordered_paths;
    std::vector<double> reference_interior_spans;
    std::vector<fpga::Coord> painted_coords;
    std::vector<Referable<rtl::Inst>*> inputs;
    Referable<rtl::Inst>* output = nullptr;
};

struct Fixture
{
    static constexpr int tree_count = 128;
    static constexpr int input_count = 10;
    static constexpr int register_count = 10;
    static constexpr int combinational_count = 100;
    static constexpr int chip_width = 100;
    static constexpr int chip_height = 100;
    static constexpr double clock_period_ns = 3.2;

    rtl::Design design;
    Referable<rtl::Module> top_module;
    Referable<rtl::Module> primitive_module;
    std::vector<std::unique_ptr<Referable<rtl::Cell>>> cells;
    std::vector<std::unique_ptr<Referable<rtl::Inst>>> insts;
    std::vector<PaintedTree> trees;
    clk::Clocks clocks;
    technology::Tech tech;
    fpga::TileType tile_type;
    std::map<std::string, std::string> assignments;
    std::mt19937 random{0x0a711e5u};
    int next_designator = 1;

    explicit Fixture(bool build_linear_design = true)
    {
        resetDevice();
        initializeRtl();
        configureTechnology();
        buildClock();
        trees.reserve(tree_count);
        if (build_linear_design) {
            for (int id = 0; id < tree_count; ++id) {
                buildTree(id, static_cast<Direction>(id%8));
            }
        }
    }

    void resetDevice()
    {
        tile_type = fpga::TileType{"SYNTHETIC_OUTLINE_TILE", 1, 0};
        tile_type.sites.push_back(fpga::SiteModel{
            .name = "SITE_X0Y0", .type = "IO", .pos = 0});

        fpga::Device& device = fpga::Device::current();
        device.tile_grid.clear();
        device.tile_grid.resize(chip_width*chip_height);
        device.size_width = chip_width;
        device.size_height = chip_height;
        device.grid_spec.size = {chip_width, chip_height};
        device.cnt_luts = chip_width*chip_height*8;
        device.cnt_regs = chip_width*chip_height*8;
        device.pins.clear();
        device.x_to_grid.clear();
        device.y_to_grid.clear();
        for (int coordinate = -2; coordinate <= chip_width + 2; ++coordinate) {
            device.x_to_grid[coordinate] = std::clamp(coordinate, 0, chip_width - 1);
            device.y_to_grid[coordinate] = std::clamp(coordinate, 0, chip_height - 1);
        }
        for (int y = 0; y < chip_height; ++y) {
            for (int x = 0; x < chip_width; ++x) {
                auto& tile = device.tile_grid[static_cast<size_t>(y*chip_width + x)];
                tile.coord = {x, y};
                tile.name = tile.coord;
                tile.cb_coord = tile.coord;
                tile.type = fpga::Tile::TILE_IO;
                tile.tile_type = &tile_type;
                tile.cb_type = nullptr;
                tile.cb.type = nullptr;
                tile.sites = {"SITE_X0Y0"};
                tile.site_types = {"IO"};
                tile.elements_initialized = false;
            }
        }
    }

    void initializeRtl()
    {
        top_module.name = "outline_puzzle_top";
        top_module.is_blackbox = false;
        primitive_module.name = "outline_puzzle_primitives";
        primitive_module.is_blackbox = true;
        primitive_module.parent_ref.set(&top_module);

        design.top_cell.name = "top";
        design.top_cell.type = "top";
        design.top_cell.module_ref.set(&top_module);
        design.top.cell_ref.set(&design.top_cell);
        design.top.depth = 0;
        design.top.pos = -1;
        constexpr size_t top_port_count = tree_count*(244 + 1);
        design.top_cell.ports.reserve(top_port_count);
        design.top.conns.reserve(top_port_count);
        cells.reserve(tree_count*(244 + 32 + 128) + 1);
        insts.reserve(cells.capacity());
        top_module.nets.reserve(tree_count*(244 + 32 + 128 + 8));
    }

    void configureTechnology()
    {
        technology::Tech::clocked_ports.clear();
        technology::Tech::buffers_ports.clear();
        technology::Tech::comb_delays.map.clear();
        technology::Tech::clocked_ports.emplace("REG", "C");
        technology::Tech::buffers_ports.emplace("IBUF", "O");
        technology::Tech::buffers_ports.emplace("OBUF", "O");
        // Ten logic arcs between registers consume most of the 3.2 ns period.
        technology::Tech::comb_delays.map["LOGIC2"] = {
            2, {0.30, 0.30}
        };
        technology::Tech::comb_delays.map["LOGIC3"] = {
            3, {0.30, 0.30, 0.30}
        };
        technology::Tech::comb_delays.map["LOGIC1"] = {
            1, {0.30}
        };
    }

    Referable<rtl::Inst>* makeInst(
        const std::string& name, const std::string& type,
        const std::vector<std::pair<std::string, int>>& ports)
    {
        auto cell = std::make_unique<Referable<rtl::Cell>>();
        cell->name = name;
        cell->type = type;
        cell->module_ref.set(&primitive_module);
        cell->ports.reserve(ports.size());
        int input_index = 0;
        int output_index = 0;
        for (const auto& [port_name, port_type] : ports) {
            rtl::Port port;
            port.name = port_name;
            port.type = static_cast<decltype(port.type)>(port_type);
            if (port.type == rtl::Port::PORT_IN) {
                port.index = input_index++;
            }
            else if (port.type == rtl::Port::PORT_OUT) {
                port.index = output_index++;
            }
            cell->ports.emplace_back(std::move(port));
        }

        auto inst = std::make_unique<Referable<rtl::Inst>>();
        inst->cell_ref.set(cell.get());
        inst->cnt_inputs = input_index;
        inst->cnt_outputs = output_index;
        inst->pos = -1;
        inst->conns.reserve(cell->ports.size());
        for (auto& port : cell->ports) {
            auto& connection = inst->conns.emplace_back();
            connection.port_ref.set(&port);
            connection.inst_ref.set(inst.get());
        }

        Referable<rtl::Inst>* result = inst.get();
        cells.push_back(std::move(cell));
        insts.push_back(std::move(inst));
        return result;
    }

    Referable<rtl::Conn>* conn(Referable<rtl::Inst>* inst,
                              const std::string& port_name)
    {
        for (auto& candidate : inst->conns) {
            if (candidate.port_ref.peer && candidate.port_ref->name == port_name) {
                return &candidate;
            }
        }
        return nullptr;
    }

    void recordNet(Referable<rtl::Conn>* output, Referable<rtl::Conn>* input)
    {
        require(output && input, "synthetic outline net has a missing endpoint");
        int designator = next_designator++;
        output->port_ref->designator = designator;
        input->port_ref->designator = designator;
        input->set(output);
        auto& net = top_module.nets.emplace_back();
        net.name = "outline_net_" + std::to_string(designator);
        net.designators.push_back(designator);
    }

    void connect(Referable<rtl::Inst>* driver, const std::string& output_name,
                 Referable<rtl::Inst>* sink, const std::string& input_name)
    {
        recordNet(conn(driver, output_name), conn(sink, input_name));
    }

    Referable<rtl::Conn>* addTopPort(const std::string& name, int type)
    {
        rtl::Port port;
        port.name = name;
        port.type = static_cast<decltype(port.type)>(type);
        port.index = static_cast<int>(design.top_cell.ports.size());
        port.designator = next_designator++;
        port.is_global = true;
        design.top_cell.ports.emplace_back(std::move(port));
        auto& connection = design.top.conns.emplace_back();
        connection.port_ref.set(&design.top_cell.ports.back());
        return &connection;
    }

    void connectTopInput(const std::string& port_name,
                         Referable<rtl::Inst>* input_buffer)
    {
        Referable<rtl::Conn>* top_connection = addTopPort(
            port_name, rtl::Port::PORT_IN);
        recordNet(top_connection, conn(input_buffer, "I"));
    }

    void connectTopOutput(const std::string& port_name,
                          Referable<rtl::Inst>* output_buffer)
    {
        Referable<rtl::Conn>* top_connection = addTopPort(
            port_name, rtl::Port::PORT_OUT);
        Referable<rtl::Conn>* output = conn(output_buffer, "O");
        require(output, "synthetic output buffer has no output");
        output->port_ref->designator = top_connection->port_ref->designator;
        top_connection->set(output);
    }

    void buildClock()
    {
        Referable<rtl::Inst>* source = makeInst(
            "clock_source", "CLOCK_SOURCE", {{"O", rtl::Port::PORT_OUT}});
        Referable<rtl::Conn>* output = conn(source, "O");
        clocks.clocks_list.emplace_back(rtl::Clock{
            .name = "outline_clock",
            .conn_ptr = output,
            .conn_name = "clock_source.O",
            .period_ns = clock_period_ns,
            .duty = 50,
        });
    }

    Referable<rtl::Inst>* clockSource()
    {
        return insts.front().get();
    }

    fpga::Coord edgeCoordinate(Direction direction, int transverse,
                               bool destination) const
    {
        transverse = std::clamp(transverse, 1, chip_width - 2);
        switch (direction) {
        case Direction::left_to_right:
            return {destination ? chip_width - 1 : 0, transverse};
        case Direction::right_to_left:
            return {destination ? 0 : chip_width - 1, transverse};
        case Direction::top_to_bottom:
            return {transverse, destination ? chip_height - 1 : 0};
        case Direction::bottom_to_top:
            return {transverse, destination ? 0 : chip_height - 1};
        case Direction::northwest_to_southeast:
            if (destination) return {chip_width - 1, chip_height - 1};
            return transverse%2 == 0 ? fpga::Coord{0, transverse}
                                     : fpga::Coord{transverse, 0};
        case Direction::southeast_to_northwest:
            if (destination) return {0, 0};
            return transverse%2 == 0 ? fpga::Coord{chip_width - 1, transverse}
                                     : fpga::Coord{transverse, chip_height - 1};
        case Direction::southwest_to_northeast:
            if (destination) return {chip_width - 1, 0};
            return transverse%2 == 0 ? fpga::Coord{0, transverse}
                                     : fpga::Coord{transverse, chip_height - 1};
        case Direction::northeast_to_southwest:
            if (destination) return {0, chip_height - 1};
            return transverse%2 == 0 ? fpga::Coord{chip_width - 1, transverse}
                                     : fpga::Coord{transverse, 0};
        }
        return {};
    }

    fpga::Coord paintedCoordinate(const fpga::Coord& source,
                                  const fpga::Coord& destination,
                                  int ordinal, int total, int random_walk)
    {
        double fraction = static_cast<double>(ordinal)/(total - 1);
        double dx = destination.x - source.x;
        double dy = destination.y - source.y;
        double length = std::max(1.0, std::sqrt(dx*dx + dy*dy));
        int x = static_cast<int>(std::lround(
            source.x + fraction*dx - random_walk*dy/length));
        int y = static_cast<int>(std::lround(
            source.y + fraction*dy + random_walk*dx/length));
        return {std::clamp(x, 0, chip_width - 1),
                std::clamp(y, 0, chip_height - 1)};
    }

    void addPin(const std::string& port_name, const fpga::Coord& coordinate)
    {
        fpga::Device& device = fpga::Device::current();
        std::string pin_name = "PIN_" + port_name;
        std::string tile_name = tile_type.name + "_X"
            + std::to_string(coordinate.x) + "Y" + std::to_string(coordinate.y);
        device.pins.push_back(fpga::Pin{
            pin_name, "SYNTHETIC", "SITE_X0Y0", tile_name, "", coordinate});
        assignments[port_name] = pin_name;
    }

    void paint(Referable<rtl::Inst>* inst, const fpga::Coord& coordinate)
    {
        fpga::Device& device = fpga::Device::current();
        auto& tile = device.tile_grid[static_cast<size_t>(
            coordinate.y*chip_width + coordinate.x)];
        tile.assign(inst);
        inst->coord = coordinate;
        inst->pos = 0;
        inst->outline.x = static_cast<float>(coordinate.x)*9.95F/(chip_width - 1);
        inst->outline.y = static_cast<float>(coordinate.y)*9.95F/(chip_height - 1);
    }

    Referable<rtl::Inst>* makeRegister(const std::string& name)
    {
        Referable<rtl::Inst>* reg = makeInst(name, "REG", {
            {"D", rtl::Port::PORT_IN},
            {"C", rtl::Port::PORT_IN},
            {"Q", rtl::Port::PORT_OUT},
        });
        connect(clockSource(), "O", reg, "C");
        return reg;
    }

    void buildTree(int id, Direction direction)
    {
        std::uniform_int_distribution<int> transverse_distribution(10, 89);
        std::uniform_int_distribution<int> end_offset_distribution(-14, 14);
        std::uniform_int_distribution<int> input_offset_distribution(-5, 5);
        std::uniform_int_distribution<int> walk_distribution(-1, 1);
        int start_transverse = transverse_distribution(random);
        int end_transverse = std::clamp(
            start_transverse + end_offset_distribution(random), 5, 94);

        PaintedTree tree;
        tree.id = id;
        tree.direction = direction;
        tree.inputs.reserve(input_count);
        tree.ordered_cells.reserve(combinational_count + register_count + 2);
        tree.painted_coords.reserve(tree.ordered_cells.capacity());

        for (int input = 0; input < input_count; ++input) {
            std::string port_name = "input_" + std::to_string(id)
                + "_" + std::to_string(input);
            Referable<rtl::Inst>* buffer = makeInst(
                "tree_" + std::to_string(id) + "." + port_name, "IBUF",
                {{"I", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
            fpga::Coord coordinate = edgeCoordinate(
                direction, start_transverse + input_offset_distribution(random), false);
            paint(buffer, coordinate);
            addPin(port_name, coordinate);
            connectTopInput(port_name, buffer);
            tree.inputs.push_back(buffer);
        }

        Referable<rtl::Inst>* driver = tree.inputs.front();
        std::string driver_port = "O";
        tree.ordered_cells.push_back(driver);
        tree.painted_coords.push_back(driver->coord);
        int random_walk = 0;
        constexpr int ordered_count = combinational_count + register_count + 2;
        fpga::Coord source_coordinate = driver->coord;
        fpga::Coord destination_coordinate = edgeCoordinate(
            direction, end_transverse, true);
        int ordinal = 1;
        int next_side_input = 1;
        for (int logic_index = 0; logic_index < combinational_count; ++logic_index) {
            Referable<rtl::Inst>* logic = makeInst(
                "tree_" + std::to_string(id) + ".logic_"
                    + std::to_string(logic_index),
                "LOGIC2", {{"I0", rtl::Port::PORT_IN},
                            {"I1", rtl::Port::PORT_IN},
                            {"O", rtl::Port::PORT_OUT}});
            connect(driver, driver_port, logic, "I0");
            if (next_side_input < input_count
                && logic_index == next_side_input - 1) {
                connect(tree.inputs[static_cast<size_t>(next_side_input)],
                        "O", logic, "I1");
                ++next_side_input;
            }
            random_walk = std::clamp(
                random_walk + walk_distribution(random), -6, 6);
            fpga::Coord coordinate = paintedCoordinate(
                source_coordinate, destination_coordinate, ordinal++,
                ordered_count, random_walk);
            paint(logic, coordinate);
            tree.ordered_cells.push_back(logic);
            tree.painted_coords.push_back(coordinate);
            driver = logic;
            driver_port = "O";

            if ((logic_index + 1)%(combinational_count/register_count) == 0) {
                Referable<rtl::Inst>* reg = makeRegister(
                    "tree_" + std::to_string(id) + ".reg_"
                        + std::to_string((logic_index + 1)
                                         /(combinational_count/register_count) - 1));
                connect(driver, driver_port, reg, "D");
                coordinate = paintedCoordinate(
                    source_coordinate, destination_coordinate, ordinal++,
                    ordered_count, random_walk);
                paint(reg, coordinate);
                tree.ordered_cells.push_back(reg);
                tree.painted_coords.push_back(coordinate);
                driver = reg;
                driver_port = "Q";
            }
        }

        std::string output_port = "output_" + std::to_string(id);
        tree.output = makeInst(
            "tree_" + std::to_string(id) + "." + output_port, "OBUF",
            {{"I", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
        connect(driver, driver_port, tree.output, "I");
        fpga::Coord output_coordinate = destination_coordinate;
        paint(tree.output, output_coordinate);
        addPin(output_port, output_coordinate);
        connectTopOutput(output_port, tree.output);
        tree.ordered_cells.push_back(tree.output);
        tree.painted_coords.push_back(output_coordinate);
        tree.ordered_paths.push_back(tree.ordered_cells);
        trees.push_back(std::move(tree));
    }

    fpga::Coord branchingDestination(Direction direction) const
    {
        fpga::Coord vector = directionVector(direction);
        return {
            vector.x > 0 ? chip_width - 1 : (vector.x < 0 ? 0 : chip_width/2),
            vector.y > 0 ? chip_height - 1 : (vector.y < 0 ? 0 : chip_height/2),
        };
    }

    fpga::Coord randomOppositeSource(Direction direction)
    {
        fpga::Coord vector = directionVector(direction);
        std::uniform_int_distribution<int> group_distribution(0, 2);
        std::uniform_int_distribution<int> full_distribution(1, chip_width - 2);
        std::uniform_int_distribution<int> low_distribution(1, chip_width/2 - 1);
        std::uniform_int_distribution<int> high_distribution(
            chip_width/2, chip_width - 2);
        int group = group_distribution(random);
        if (vector.x > 0) {
            if (group == 0) return {0, full_distribution(random)};
            if (group == 1) return {low_distribution(random), 0};
            return {low_distribution(random), chip_height - 1};
        }
        if (vector.x < 0) {
            if (group == 0) return {chip_width - 1, full_distribution(random)};
            if (group == 1) return {high_distribution(random), 0};
            return {high_distribution(random), chip_height - 1};
        }
        if (vector.y > 0) {
            if (group == 0) return {full_distribution(random), 0};
            if (group == 1) return {0, low_distribution(random)};
            return {chip_width - 1, low_distribution(random)};
        }
        if (group == 0) return {full_distribution(random), chip_height - 1};
        if (group == 1) return {0, high_distribution(random)};
        return {chip_width - 1, high_distribution(random)};
    }

    fpga::Coord coordinateFromProjection(Direction direction, double projection,
                                         double perpendicular) const
    {
        fpga::Coord vector = directionVector(direction);
        double denominator = vector.x*vector.x + vector.y*vector.y;
        fpga::Coord best{};
        double best_error = 1e100;
        for (int candidate_perpendicular = -2*chip_width;
             candidate_perpendicular <= 2*chip_width;
             ++candidate_perpendicular) {
            double x = (vector.x*projection
                        - vector.y*candidate_perpendicular)/denominator;
            double y = (vector.y*projection
                        + vector.x*candidate_perpendicular)/denominator;
            if (x < 0 || x > chip_width - 1 || y < 0 || y > chip_height - 1) {
                continue;
            }
            double error = std::abs(candidate_perpendicular - perpendicular);
            if (error < best_error) {
                best_error = error;
                best = {static_cast<int>(std::lround(x)),
                        static_cast<int>(std::lround(y))};
            }
        }
        return best;
    }

    double coordinateProgress(const fpga::Coord& coordinate,
                              Direction direction) const
    {
        fpga::Coord vector = directionVector(direction);
        return vector.x*coordinate.x + vector.y*coordinate.y;
    }

    double coordinatePerpendicular(const fpga::Coord& coordinate,
                                   Direction direction) const
    {
        fpga::Coord vector = directionVector(direction);
        return -vector.y*coordinate.x + vector.x*coordinate.y;
    }

    struct BranchSubtree
    {
        Referable<rtl::Inst>* output = nullptr;
        std::string output_port;
        fpga::Coord coordinate;
        double max_source_progress = 0;
        double perpendicular_sum = 0;
        int leaves = 0;
        std::vector<std::vector<Referable<rtl::Inst>*>> paths;
    };

    struct DecoratedEdge
    {
        Referable<rtl::Inst>* output = nullptr;
        std::string output_port;
        std::vector<Referable<rtl::Inst>*> cells;
    };

    DecoratedEdge decorateBranchEdge(
        int tree_id, int edge_id, Referable<rtl::Inst>* driver,
        std::string driver_port, const fpga::Coord& from,
        const fpga::Coord& to, const std::vector<char>& tokens)
    {
        DecoratedEdge result{driver, std::move(driver_port), {}};
        result.cells.reserve(tokens.size());
        for (size_t index = 0; index < tokens.size(); ++index) {
            Referable<rtl::Inst>* cell = nullptr;
            std::string input_port;
            std::string output_port;
            std::string name = "branch_tree_" + std::to_string(tree_id)
                + ".edge_" + std::to_string(edge_id) + "_"
                + std::to_string(index);
            if (tokens[index] == 'R') {
                cell = makeRegister(name + "_reg");
                input_port = "D";
                output_port = "Q";
            }
            else {
                cell = makeInst(name + "_logic", "LOGIC1",
                    {{"I", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
                input_port = "I";
                output_port = "O";
            }
            connect(result.output, result.output_port, cell, input_port);
            double fraction = static_cast<double>(index + 1)/(tokens.size() + 1);
            fpga::Coord coordinate{
                static_cast<int>(std::lround(from.x + fraction*(to.x - from.x))),
                static_cast<int>(std::lround(from.y + fraction*(to.y - from.y))),
            };
            paint(cell, coordinate);
            result.output = cell;
            result.output_port = std::move(output_port);
            result.cells.push_back(cell);
        }
        return result;
    }

    BranchSubtree buildBranchSubtree(
        PaintedTree& tree, int tree_id, Direction direction, int level,
        int depth, const fpga::Coord& destination,
        const std::vector<std::vector<char>>& edge_tokens,
        int& edge_cursor, int& node_serial, int& input_serial)
    {
        if (level == depth) {
            std::string port_name = "branch_input_" + std::to_string(tree_id)
                + "_" + std::to_string(input_serial++);
            Referable<rtl::Inst>* input = makeInst(
                "branch_tree_" + std::to_string(tree_id) + "." + port_name,
                "IBUF", {{"I", rtl::Port::PORT_IN},
                           {"O", rtl::Port::PORT_OUT}});
            fpga::Coord coordinate = randomOppositeSource(direction);
            paint(input, coordinate);
            addPin(port_name, coordinate);
            connectTopInput(port_name, input);
            tree.inputs.push_back(input);
            return BranchSubtree{
                .output = input,
                .output_port = "O",
                .coordinate = coordinate,
                .max_source_progress = coordinateProgress(coordinate, direction),
                .perpendicular_sum = coordinatePerpendicular(coordinate, direction),
                .leaves = 1,
                .paths = {{input}},
            };
        }

        std::array<BranchSubtree, 3> children;
        double max_source_progress = -1000000;
        double perpendicular_sum = 0;
        int leaves = 0;
        for (BranchSubtree& child : children) {
            child = buildBranchSubtree(
                tree, tree_id, direction, level + 1, depth, destination,
                edge_tokens, edge_cursor, node_serial, input_serial);
            max_source_progress = std::max(
                max_source_progress, child.max_source_progress);
            perpendicular_sum += child.perpendicular_sum;
            leaves += child.leaves;
        }

        double destination_progress = coordinateProgress(destination, direction);
        double fraction = static_cast<double>(depth - level)/(depth + 1);
        double node_progress = max_source_progress
            + fraction*(destination_progress - max_source_progress);
        fpga::Coord coordinate = coordinateFromProjection(
            direction, node_progress, perpendicular_sum/leaves);
        Referable<rtl::Inst>* node = makeInst(
            "branch_tree_" + std::to_string(tree_id) + ".fork_"
                + std::to_string(node_serial++),
            "LOGIC3", {{"I0", rtl::Port::PORT_IN},
                        {"I1", rtl::Port::PORT_IN},
                        {"I2", rtl::Port::PORT_IN},
                        {"O", rtl::Port::PORT_OUT}});
        paint(node, coordinate);

        std::vector<std::vector<Referable<rtl::Inst>*>> paths;
        for (size_t child_index = 0; child_index < children.size(); ++child_index) {
            int edge_id = edge_cursor++;
            BranchSubtree& child = children[child_index];
            DecoratedEdge edge = decorateBranchEdge(
                tree_id, edge_id, child.output, child.output_port,
                child.coordinate, coordinate,
                edge_tokens[static_cast<size_t>(edge_id)]);
            connect(edge.output, edge.output_port, node,
                    "I" + std::to_string(child_index));
            for (auto& path : child.paths) {
                path.insert(path.end(), edge.cells.begin(), edge.cells.end());
                path.push_back(node);
                paths.push_back(std::move(path));
            }
        }
        return BranchSubtree{
            .output = node,
            .output_port = "O",
            .coordinate = coordinate,
            .max_source_progress = max_source_progress,
            .perpendicular_sum = perpendicular_sum,
            .leaves = leaves,
            .paths = std::move(paths),
        };
    }

    void buildBranchingTree(int id, Direction direction, int depth,
                            int total_registers, int total_combinational)
    {
        int power = 1;
        for (int level = 0; level < depth; ++level) power *= 3;
        int internal_nodes = (power - 1)/2;
        require(total_combinational >= internal_nodes,
                "branching tree needs more combinational fork cells");
        int edge_count = internal_nodes*3 + 1;
        std::vector<std::vector<char>> edge_tokens(
            static_cast<size_t>(edge_count));
        std::vector<int> edge_order(static_cast<size_t>(edge_count));
        std::iota(edge_order.begin(), edge_order.end(), 0);
        std::shuffle(edge_order.begin(), edge_order.end(), random);
        std::vector<char> tokens(static_cast<size_t>(total_registers), 'R');
        tokens.insert(tokens.end(),
                      static_cast<size_t>(total_combinational - internal_nodes), 'C');
        std::shuffle(tokens.begin(), tokens.end(), random);
        for (size_t index = 0; index < tokens.size(); ++index) {
            edge_tokens[static_cast<size_t>(edge_order[index])].push_back(tokens[index]);
        }

        PaintedTree tree;
        tree.id = id;
        tree.direction = direction;
        tree.inputs.reserve(static_cast<size_t>(power));
        fpga::Coord destination = branchingDestination(direction);
        int edge_cursor = 0;
        int node_serial = 0;
        int input_serial = 0;
        BranchSubtree root = buildBranchSubtree(
            tree, id, direction, 0, depth, destination, edge_tokens,
            edge_cursor, node_serial, input_serial);

        std::string output_port_name = "branch_output_" + std::to_string(id);
        tree.output = makeInst(
            "branch_tree_" + std::to_string(id) + "." + output_port_name,
            "OBUF", {{"I", rtl::Port::PORT_IN},
                       {"O", rtl::Port::PORT_OUT}});
        paint(tree.output, destination);
        int root_edge_id = edge_cursor++;
        DecoratedEdge root_edge = decorateBranchEdge(
            id, root_edge_id, root.output, root.output_port,
            root.coordinate, destination,
            edge_tokens[static_cast<size_t>(root_edge_id)]);
        connect(root_edge.output, root_edge.output_port, tree.output, "I");
        addPin(output_port_name, destination);
        connectTopOutput(output_port_name, tree.output);
        for (auto& path : root.paths) {
            path.insert(path.end(), root_edge.cells.begin(), root_edge.cells.end());
            path.push_back(tree.output);
            tree.ordered_paths.push_back(std::move(path));
        }
        require(edge_cursor == edge_count,
                "branching generator did not consume every tree edge");
        tree.ordered_cells = tree.ordered_paths.front();
        trees.push_back(std::move(tree));
    }

    void buildBranchingDesign(int depth, int total_registers,
                              int total_combinational)
    {
        for (int id = 0; id < tree_count; ++id) {
            buildBranchingTree(id, static_cast<Direction>(id%8), depth,
                               total_registers, total_combinational);
        }
    }

    void clearPlacement()
    {
        for (auto& inst : insts) {
            inst->tile.clear();
            inst->coord = {-1, -1};
            inst->pos = -1;
            inst->outline = rtl::OutlineInfo{.x = -1, .y = -1, .fixed = false};
        }
    }
};

// These are placement-quality bounds, not legality requirements. Allow modest
// contraction/local reordering from setup-slack-driven attraction (strength 2)
// while still rejecting collapsed or globally reversed chains. Fixed I/O and
// complete connectivity are checked independently and remain strict.
constexpr double minimumOutlineSpanRatio = 0.75;
constexpr double minimumOutlinePathCorrelation = 0.59;

struct OrderingStats
{
    double mean_adjacent_order = 0;
    double minimum_adjacent_order = 1;
    double mean_correlation = 0;
    double minimum_correlation = 1;
    double minimum_span_ratio = 100;
    int failing_paths = 0;
};

double rankCorrelation(const std::vector<Referable<rtl::Inst>*>& path,
                       Direction direction)
{
    size_t count = path.size();
    double mean_index = (count - 1)*0.5;
    double mean_position = 0;
    for (const auto* cell : path) {
        mean_position += progress(*cell, direction);
    }
    mean_position /= count;
    double covariance = 0;
    double index_variance = 0;
    double position_variance = 0;
    for (size_t index = 0; index < count; ++index) {
        double index_delta = static_cast<double>(index) - mean_index;
        double position_delta = progress(*path[index], direction)
            - mean_position;
        covariance += index_delta*position_delta;
        index_variance += index_delta*index_delta;
        position_variance += position_delta*position_delta;
    }
    if (position_variance == 0) {
        return 0;
    }
    return covariance/std::sqrt(index_variance*position_variance);
}

OrderingStats measureOrdering(const std::vector<PaintedTree>& trees)
{
    OrderingStats result;
    for (const PaintedTree& tree : trees) {
      for (size_t path_index = 0; path_index < tree.ordered_paths.size(); ++path_index) {
        const auto& path = tree.ordered_paths[path_index];
        int ordered_edges = 0;
        for (size_t index = 1; index < path.size(); ++index) {
            if (progress(*path[index], tree.direction) + 0.01F
                >= progress(*path[index - 1], tree.direction)) {
                ++ordered_edges;
            }
        }
        double adjacent_order = static_cast<double>(ordered_edges)
            /(path.size() - 1);
        double correlation = rankCorrelation(path, tree.direction);
        // Exclude fixed anchors: comparing path.back() with tree.output
        // compared the same cell and could not detect a collapsed interior.
        double span = progress(*path[path.size()-2], tree.direction)
            - progress(*path[1], tree.direction);
        double reference_span = tree.reference_interior_spans.empty()
            ? span : tree.reference_interior_spans.at(path_index);
        double span_ratio = reference_span > 0 ? span/reference_span : 0;
        result.mean_adjacent_order += adjacent_order;
        result.mean_correlation += correlation;
        result.minimum_adjacent_order = std::min(
            result.minimum_adjacent_order, adjacent_order);
        result.minimum_correlation = std::min(
            result.minimum_correlation, correlation);
        result.minimum_span_ratio = std::min(result.minimum_span_ratio, span_ratio);
        if (adjacent_order < 0.90 || span_ratio < minimumOutlineSpanRatio) {
            ++result.failing_paths;
        }
      }
    }
    size_t path_count = 0;
    for (const PaintedTree& tree : trees) path_count += tree.ordered_paths.size();
    result.mean_adjacent_order /= path_count;
    result.mean_correlation /= path_count;
    return result;
}

void orderingChecksDetectCollapsedInterior()
{
    Referable<rtl::Inst> input, first, last, output;
    input.outline.x = 0; first.outline.x = 2;
    last.outline.x = 8; output.outline.x = 10;
    PaintedTree tree;
    tree.output = &output;
    tree.ordered_paths = {{&input, &first, &last, &output}};
    tree.reference_interior_spans = {6};
    require(measureOrdering({tree}).minimum_span_ratio == 1,
            "interior span checker rejected its reference");
    last.outline.x = 6.56F;
    require(measureOrdering({tree}).minimum_span_ratio >= minimumOutlineSpanRatio,
            "interior span checker rejected permitted timing-driven contraction");
    last.outline.x = 6.2F;
    require(measureOrdering({tree}).minimum_span_ratio < minimumOutlineSpanRatio,
            "interior span checker accepted excessive contraction");
    first.outline.x = last.outline.x = 5;
    auto collapsed = measureOrdering({tree});
    require(collapsed.minimum_span_ratio == 0 && collapsed.failing_paths == 1,
            "fixed endpoints hid a collapsed path interior");
    first.outline.x = 8; last.outline.x = 2;
    require(measureOrdering({tree}).minimum_adjacent_order < 1,
            "ordering checker missed a reversed interior edge");
}

void runPaintedPuzzle(Fixture& fixture, const std::string& label,
                      int expected_inputs_per_tree, int expected_registers_per_tree,
                      int expected_combinational_per_tree)
{
    require(fixture.trees.size() == Fixture::tree_count,
            "generator produced the wrong tree count");
    for (const PaintedTree& tree : fixture.trees) {
        require(tree.inputs.size() == static_cast<size_t>(expected_inputs_per_tree),
                "generator produced the wrong input I/O count");
        require(!tree.ordered_paths.empty(),
                "generator produced no source-to-destination paths");
    }
    for (auto& tree : fixture.trees) {
        for (const auto& path : tree.ordered_paths) {
            require(path.size() >= 4, "path needs at least two movable interior cells");
            const double span = progress(*path[path.size()-2], tree.direction)
                - progress(*path[1], tree.direction);
            require(span > 0, "reference path has no interior span");
            tree.reference_interior_spans.push_back(span);
        }
    }
    OrderingStats painted_stats = measureOrdering(fixture.trees);
    std::cout << "OUTLINE_GENERATION case=" << label
              << " paths=";
    size_t generated_path_count = 0;
    for (const PaintedTree& tree : fixture.trees) {
        generated_path_count += tree.ordered_paths.size();
    }
    std::cout << generated_path_count
              << " adjacent_min=" << painted_stats.minimum_adjacent_order
              << " correlation_min=" << painted_stats.minimum_correlation
              << " span_ratio_min=" << painted_stats.minimum_span_ratio
              << " failing_paths=" << painted_stats.failing_paths << '\n';
    require(painted_stats.failing_paths == 0,
            "painting generator did not create ordered edge-to-edge trees");

    fixture.tech.timings.tech = &fixture.tech;
    fixture.tech.timings.makeTimingsList(fixture.design, fixture.clocks);
    fixture.tech.timings.calculateTimings();
    fixture.tech.place.place_timing.tech = &fixture.tech;
    const auto painted_timing = fixture.tech.place.place_timing.analyze(fixture.tech.timings);
    std::cout << "OUTLINE_REFERENCE_TIMING endpoints=" << painted_timing.endpoints
              << " wns_ns=" << painted_timing.worst_slack_ns
              << " violations=" << painted_timing.violated_endpoints << std::endl;
    require(painted_timing.endpoints == static_cast<size_t>(Fixture::tree_count*expected_registers_per_tree)
                && painted_timing.unplaced_edges == 0,
            "painted reference did not exercise placed timing paths");

    fixture.clearPlacement();
    auto estimate_started = scalepnr::ElapsedClock::now();
    pnr::EstimateDesign estimate;
    estimate.tech = &fixture.tech;
    estimate.clocks = &fixture.clocks;
    estimate.estimateDesign(fixture.design);
    double estimate_seconds = std::chrono::duration<double>(
        scalepnr::ElapsedClock::now() - estimate_started).count();
    std::cout << "OUTLINE_PUZZLE_PHASE case=" << label
              << " phase=estimate elapsed_s=" << estimate_seconds << std::endl;
    require(estimate.data_outs.size() == Fixture::tree_count,
            "EstimateDesign lost painted output trees");
    int clocked_registers = 0;
    int combinational_cells = 0;
    for (const auto& inst : fixture.insts) {
        if (inst->cell_ref->type == "REG" && inst->cnt_clocks == 1) {
            ++clocked_registers;
        }
        if (inst->cell_ref->type == "LOGIC1"
            || inst->cell_ref->type == "LOGIC2"
            || inst->cell_ref->type == "LOGIC3") {
            ++combinational_cells;
        }
    }
    require(clocked_registers == Fixture::tree_count*expected_registers_per_tree,
            "synthetic register trees were not attached to the 3.2 ns clock");
    require(combinational_cells
                == Fixture::tree_count*expected_combinational_per_tree,
            "generator produced the wrong number of combinational cells");

    pnr::OutlineDesign outline;
    outline.tech = &fixture.tech;
    auto anchors_started = scalepnr::ElapsedClock::now();
    outline.placeIOBs(estimate.data_outs, fixture.assignments);
    outline.placeInstIOBs(fixture.design.top, fixture.assignments);
    std::map<rtl::Inst*, std::pair<float, float>> fixed_positions;
    for (const auto& inst : fixture.insts)
        if (inst->outline.fixed)
            fixed_positions.emplace(inst.get(), std::pair{inst->outline.x, inst->outline.y});
    outline.debug_snapshot = [&](const std::string&) {
        for (const auto& [inst, position] : fixed_positions)
            require(inst->outline.fixed && inst->outline.x == position.first
                        && inst->outline.y == position.second,
                    "Outline moved fixed I/O " + inst->makeName());
    };
    double anchors_seconds = std::chrono::duration<double>(
        scalepnr::ElapsedClock::now() - anchors_started).count();
    std::cout << "OUTLINE_PUZZLE_PHASE case=" << label
              << " phase=anchors elapsed_s=" << anchors_seconds << std::endl;
    outline.optimizeOutline(estimate.data_outs);
    size_t expected_edges = 0;
    for (const auto& inst : fixture.insts) {
        if (inst->cell_ref->type == "CLOCK_SOURCE") continue;
        for (auto& input : inst->conns) {
            if (input.port_ref->type != rtl::Port::PORT_IN
                || fixture.tech.check_clocked(inst->cell_ref->type, input.port_ref->name)) continue;
            auto* driver = input.follow();
            if (driver && driver->inst_ref.peer
                && driver->inst_ref->cell_ref->module_ref->is_blackbox
                && !driver->port_ref->is_global) ++expected_edges;
        }
    }
    require(outline.optimization_edges.size() == expected_edges,
            "Outline optimization graph omitted generated data connections");
    require(!fixture.tech.place.place_timing.placement_net_weights.empty(),
            "Outline puzzle did not exercise timing-weighted attraction");

    int fixed_inputs = 0;
    int fixed_outputs = 0;
    for (const PaintedTree& tree : fixture.trees) {
        for (const auto* input : tree.inputs) {
            fixed_inputs += input->outline.fixed && input->tile.peer ? 1 : 0;
        }
        fixed_outputs += tree.output->outline.fixed && tree.output->tile.peer ? 1 : 0;
    }
    OrderingStats stats = measureOrdering(fixture.trees);
    if (stats.minimum_span_ratio < minimumOutlineSpanRatio) {
        double worst_span = 1;
        const PaintedTree* worst_tree = nullptr;
        size_t worst_index = 0;
        for (const auto& tree : fixture.trees) {
            for (size_t p = 0; p < tree.ordered_paths.size(); ++p) {
                const auto& path = tree.ordered_paths[p];
                const double ratio = (progress(*path[path.size()-2], tree.direction)
                    - progress(*path[1], tree.direction))/tree.reference_interior_spans[p];
                if (ratio < worst_span) {
                    worst_span = ratio; worst_tree = &tree; worst_index = p;
                }
            }
        }
        if (worst_tree) {
            std::cout << "OUTLINE_FAILED_SPAN tree=" << worst_tree->id
                      << " direction=" << int(worst_tree->direction)
                      << " ratio=" << worst_span << '\n';
            for (auto* inst : worst_tree->ordered_paths[worst_index])
                std::cout << "  " << inst->cell_ref->name
                          << " type=" << inst->cell_ref->type
                          << " xy=" << inst->outline.x*10 << ',' << inst->outline.y*10
                          << " fixed=" << inst->outline.fixed << '\n';
        }
    }
    std::vector<std::tuple<double, size_t, size_t>> worst_paths;
    for (size_t t = 0; t < fixture.trees.size(); ++t) {
        const auto& tree = fixture.trees[t];
        size_t selected = 0;
        double minimum = 2;
        for (size_t p = 0; p < tree.ordered_paths.size(); ++p) {
            double correlation = rankCorrelation(tree.ordered_paths[p], tree.direction);
            if (correlation < minimum) { minimum = correlation; selected = p; }
        }
        worst_paths.emplace_back(minimum, t, selected);
    }
    std::ranges::sort(worst_paths);
    if (stats.minimum_correlation < minimumOutlinePathCorrelation
        || stats.minimum_span_ratio < minimumOutlineSpanRatio) {
        for (size_t k = 0; k < std::min(size_t{3}, worst_paths.size()); ++k) {
            auto [correlation, t, p] = worst_paths[k];
            const auto& tree = fixture.trees[t];
            std::cout << "OUTLINE_FAILED_PATH tree=" << tree.id
                      << " direction=" << int(tree.direction)
                      << " correlation=" << correlation << '\n';
            for (auto* inst : tree.ordered_paths[p]) {
                std::cout << "  " << inst->cell_ref->name
                          << " xy=" << inst->outline.x*10 << ',' << inst->outline.y*10
                          << " fixed=" << inst->outline.fixed;
                if (inst->bunch_ref.peer)
                    std::cout << " bunch=" << inst->bunch_ref->x*10 << ',' << inst->bunch_ref->y*10;
                std::cout << '\n';
            }
        }
    }
    size_t path_count = 0;
    for (const PaintedTree& tree : fixture.trees) {
        path_count += tree.ordered_paths.size();
    }
    std::cout << "OUTLINE_DESIGN_TEST case=" << label
              << " trees=" << fixture.trees.size()
              << " total_cells=" << fixture.insts.size()
              << " paths=" << path_count
              << " fixed_inputs=" << fixed_inputs
              << " fixed_outputs=" << fixed_outputs
              << " painted_correlation_min=" << painted_stats.minimum_correlation
              << " adjacent_mean=" << stats.mean_adjacent_order
              << " adjacent_min=" << stats.minimum_adjacent_order
              << " correlation_mean=" << stats.mean_correlation
              << " correlation_min=" << stats.minimum_correlation
              << " span_ratio_min=" << stats.minimum_span_ratio
              << " failing_paths=" << stats.failing_paths << '\n';

    // Project the final plan onto Tiles only for timing measurement, after
    // Outline has finished. No packing or reference coordinates guide it.
    for (const auto& inst : fixture.insts) {
        if (inst->outline.x < 0 || inst->outline.y < 0) continue;
        inst->coord = {
            std::clamp(static_cast<int>(inst->outline.x*Fixture::chip_width/10), 0, Fixture::chip_width-1),
            std::clamp(static_cast<int>(inst->outline.y*Fixture::chip_height/10), 0, Fixture::chip_height-1)};
        inst->tile.set(&fpga::Device::current().tile_grid[
            inst->coord.y*Fixture::chip_width+inst->coord.x]);
    }
    const auto planned_timing = fixture.tech.place.place_timing.analyze(fixture.tech.timings);
    std::cout << "OUTLINE_PLANNED_TIMING endpoints=" << planned_timing.endpoints
              << " wns_ns=" << planned_timing.worst_slack_ns
              << " violations=" << planned_timing.violated_endpoints
              << " reference_wns_ns=" << painted_timing.worst_slack_ns << '\n';
    require(planned_timing.endpoints == painted_timing.endpoints
                && planned_timing.unplaced_edges == 0,
            "Outline timing report lost a generated endpoint or its placement");
    if (stats.minimum_correlation < minimumOutlinePathCorrelation) {
        // Ordering and setup timing are different checks. Show whether the
        // registers on a folded path actually have a timing deficit.
        const auto [correlation, tree_index, path_index] = worst_paths.front();
        for (auto* inst : fixture.trees[tree_index].ordered_paths[path_index]) {
            auto endpoint = std::ranges::find_if(planned_timing.endpoint_details,
                [&](const auto& item) { return item.data_in
                    && item.data_in->inst_ref.peer == inst; });
            if (endpoint == planned_timing.endpoint_details.end()) continue;
            std::cout << "OUTLINE_ORDERING_ENDPOINT name=" << inst->cell_ref->name
                      << " slack_ns=" << endpoint->slack_ns
                      << " arrival_ns=" << endpoint->arrival_ns
                      << " required_ns=" << endpoint->required_ns << '\n';
            for (const auto& edge : endpoint->critical_edges)
                std::cout << "  timing_edge=" << edge.driver->cell_ref->name
                          << " xy=" << edge.driver->coord.x << ',' << edge.driver->coord.y
                          << " -> " << edge.sink->cell_ref->name
                          << " xy=" << edge.sink->coord.x << ',' << edge.sink->coord.y
                          << " wire_ns=" << edge.wire_delay_ns << '\n';
        }
    }

    if (stats.minimum_correlation < minimumOutlinePathCorrelation) {
        const PaintedTree* worst_tree = nullptr;
        const std::vector<Referable<rtl::Inst>*>* worst_path = nullptr;
        double worst = 1;
        for (const auto& tree : fixture.trees) for (const auto& path : tree.ordered_paths) {
            double correlation = rankCorrelation(path, tree.direction);
            if (correlation < worst) { worst = correlation; worst_tree = &tree; worst_path = &path; }
        }
        if (worst_path) for (auto* cell : *worst_path) {
            std::cout << "OUTLINE_FAILED_PATH cell=" << cell->cell_ref->name
                      << " type=" << cell->cell_ref->type
                      << " progress=" << progress(*cell, worst_tree->direction)
                      << " outline=(" << cell->outline.x << ',' << cell->outline.y << ')'
                      << " fixed=" << cell->outline.fixed;
            if (cell->bunch_ref.peer)
                std::cout << " bunch=(" << cell->bunch_ref->x << ',' << cell->bunch_ref->y << ')';
            std::cout << '\n';
        }
    }

    require(fixed_inputs == Fixture::tree_count*expected_inputs_per_tree,
            "not all input I/O anchors remained fixed");
    require(fixed_outputs == Fixture::tree_count,
            "not all output I/O anchors remained fixed");
    // Timing-driven outlining may locally cross or contract neighboring cells,
    // but complete paths must still follow their anchor direction and span.
    require(stats.mean_adjacent_order >= 0.65
                && stats.minimum_adjacent_order >= 0.50,
            "OutlineDesign lost aggregate adjacent path direction");
    require(stats.mean_correlation >= 0.90
                && stats.minimum_correlation >= minimumOutlinePathCorrelation,
            "OutlineDesign lost source-to-destination path correlation");
    require(stats.minimum_span_ratio >= minimumOutlineSpanRatio,
            "OutlineDesign did not span every source-to-destination anchor");
}

void painted_timing_chains_become_taut_between_io_anchors()
{
    Fixture fixture;
    runPaintedPuzzle(fixture, "directional", Fixture::input_count,
                     Fixture::register_count, Fixture::combinational_count);
}

void branching_100kcells()
{
    // Historical case name retained for CTest compatibility. This is 51,713
    // actual cells, including 31,104 IBUFs, not 100,000 cells.
    constexpr int branch_depth = 5;
    constexpr int branch_inputs = 243;
    constexpr int registers = 32;
    constexpr int combinational = 128;
    Fixture fixture(false);
    fixture.buildBranchingDesign(branch_depth, registers, combinational);
    runPaintedPuzzle(fixture, "100Kcells", branch_inputs,
                     registers, combinational);
}

void repeated_outline_reuses_occupancy_storage()
{
    Fixture fixture(false);
    pnr::OutlineDesign outline;
    outline.tech = &fixture.tech;
    std::list<Referable<pnr::RegBunch>> bunches;
    outline.optimizeOutline(bunches);
    const auto* storage = outline.boxes1.data();
    const auto capacity = outline.boxes1.capacity();
    for (int run = 0; run < 16; ++run) {
        std::fill(outline.boxes1.begin(), outline.boxes1.end(), 7);
        outline.optimizeOutline(bunches);
        // A second run used to overwrite the raw pointer, leaking the old grid.
        require(outline.boxes1.data() == storage
                    && outline.boxes1.capacity() == capacity,
                "repeated Outline replaced rather than reused its occupancy grid");
        // Reuse must clear previous occupancy instead of preserving stale cells.
        require(outline.boxes1.size() == 4*Fixture::chip_width*Fixture::chip_height
                    && std::ranges::all_of(outline.boxes1,
                        [](int count) { return count == 0; }),
                "repeated Outline retained occupancy or resized the grid incorrectly");
    }
}

void anchored_capacity_overflow_stays_near_preferred_tile()
{
    Fixture fixture(false);
    fixture.tile_type.elements.clear();
    fixture.tile_type.elements.push_back(fpga::Element{
        .name = "REGISTER_SLOT",
        .type = fpga::ELEMENT_FD,
        .bitmap_pos = 0,
    });

    std::array<Referable<rtl::Inst>*, 3> registers{};
    for (size_t index = 0; index < registers.size(); ++index) {
        registers[index] = fixture.makeInst(
            "capacity_register_" + std::to_string(index), "FDRE",
            {{"D", rtl::Port::PORT_IN}, {"Q", rtl::Port::PORT_OUT}});
        registers[index]->outline = rtl::OutlineInfo{
            .x = 5.05F, .y = 5.05F, .fixed = false};
    }

    pnr::OutlineDesign outline;
    outline.uniform_unanchored_allocation = false;
    for (Referable<rtl::Inst>* inst : registers) {
        outline.optimization_peers[inst] = {};
    }
    outline.legalizeOutlineCapacity();

    for (Referable<rtl::Inst>* inst : registers) {
        fpga::Coord target{
            static_cast<int>(inst->outline.x*Fixture::chip_width
                             / pnr::OutlineDesign::mesh_width),
            static_cast<int>(inst->outline.y*Fixture::chip_height
                             / pnr::OutlineDesign::mesh_height),
        };
        int distance = std::abs(target.x - 50) + std::abs(target.y - 50);
        require(distance <= 1,
                "anchored capacity overflow selected a distant row-major tile");
    }
}

void anchored_capacity_keeps_fixed_output_local()
{
    Fixture fixture(false);
    fixture.tile_type.elements = {{
        .name = "REGISTER_SLOT", .type = fpga::ELEMENT_FD, .bitmap_pos = 0,
    }};
    auto* blocker = fixture.makeInst("other_register", "FDRE",
        {{"Q", rtl::Port::PORT_OUT}});
    auto* driver = fixture.makeInst("output_register", "FDRE",
        {{"Q", rtl::Port::PORT_OUT}});
    auto* output = fixture.makeInst("fixed_output", "OBUF",
        {{"I", rtl::Port::PORT_IN}});
    fixture.paint(output, {99, 50});
    output->outline.fixed = true;
    fixture.connect(driver, "Q", output, "I");
    driver->outline = blocker->outline = {5.05F, 5.05F, false};

    pnr::OutlineDesign outline;
    outline.record_capacity_history = true;
    outline.optimization_edges = {{blocker, nullptr}, {driver, output}};
    outline.optimization_peers[blocker] = {};
    outline.optimization_peers[driver] = {output};
    outline.optimization_peers[output] = {driver};
    outline.legalizeOutlineCapacity();

    const auto& trace = outline.capacity_history;
    require(trace.size() == 2 && trace[0].inst == blocker
                && trace[0].selected == fpga::Coord{50, 50},
            "first register did not fill the shared preferred Tile");
    require(trace[1].inst == driver && trace[1].selected == fpga::Coord{51, 50},
            "overflow register moved away from its fixed output in the nearest ring");
    require(static_cast<int>(driver->outline.x*Fixture::chip_width
                             / pnr::OutlineDesign::mesh_width) == 99
                && static_cast<int>(driver->outline.y*Fixture::chip_height
                                    / pnr::OutlineDesign::mesh_height) == 50,
            "capacity relaxation left an avoidable long wire to the fixed output");
    require(!driver->tile.peer && !blocker->tile.peer && output->coord == fpga::Coord{99, 50},
            "capacity planning changed a physical placement");
}
// Checks that fixed package pins guide an overflowed register toward its output.
// Called by the anchored_capacity regression and the full Outline test.

void deep_bunch_traversal_preserves_anchors()
{
    Fixture fixture(false);
    auto* reg = fixture.makeInst("register", "FDRE", {{"Q", rtl::Port::PORT_OUT}});
    auto* input = fixture.makeInst("input", "IBUF", {{"O", rtl::Port::PORT_OUT}});
    fixture.paint(input, {0, 25});
    constexpr int depth = 60000;
    std::list<Referable<pnr::RegBunch>> bunches;
    auto& root = bunches.emplace_back(pnr::RegBunch{reg});
    auto* leaf = &root;
    for (int level = 1; level < depth; ++level) {
        auto* parent = leaf;
        parent->x = level % 2 == 0 ? 4.5F : 0.5F;
        leaf = &parent->sub_bunches.emplace_back(pnr::RegBunch{reg});
        leaf->parent = parent;
    }
    leaf->reg = input;

    pnr::OutlineDesign outline;
    outline.placeIOBs(bunches, fixture.assignments);
    require(leaf->fixed && input->outline.fixed && input->coord == fpga::Coord{0, 25},
            "package visit did not preserve the fixed input in the deepest bunch");
    const float parent_before = leaf->parent->x;
    outline.attractBunch(root, 9, 0);
    require(leaf->parent->x > parent_before && leaf->x == input->outline.x,
            "attraction did not reach the deepest movable bunch with its pin fixed");
    require(!root.fixed && !reg->tile.peer, "package visit placed a core register");
    while (leaf != &root) {
        auto* parent = static_cast<Referable<pnr::RegBunch>*>(leaf->parent);
        parent->sub_bunches.pop_back();
        leaf = parent;
    }
}
// Checks pin assignment and attraction in a deep bunch hierarchy with the normal stack.
// Called by the deep_bunch_traversal regression and the full Outline test.
// The fixture must build and remove the nested bunch nodes individually.

void deep_graph_preserves_shared_comb_link()
{
    Fixture fixture(false);
    std::list<Referable<pnr::RegBunch>> bunches;
    auto& sink_bunch = bunches.emplace_back(pnr::RegBunch{});
    auto& source_bunch = bunches.emplace_back(pnr::RegBunch{});
    auto* previous = fixture.makeInst("shared_logic", "LOGIC1", {{"O", rtl::Port::PORT_OUT}});
    source_bunch.reg = previous;
    previous->bunch_ref.set(&source_bunch);
    for (int level = 0; level < 80000; ++level) {
        auto* cell = fixture.makeInst("path_" + std::to_string(level), "LOGIC1",
            {{"I", rtl::Port::PORT_IN}, {"O", rtl::Port::PORT_OUT}});
        fixture.connect(previous, "O", cell, "I");
        cell->bunch_ref.set(&sink_bunch);
        previous = cell;
    }
    sink_bunch.reg = previous;

    pnr::OutlineDesign outline;
    outline.tech = &fixture.tech;
    require(outline.prepareSharedCombLinks(bunches) == 1
                && outline.shared_comb_links.at(&sink_bunch) == std::vector<pnr::RegBunch*>{&source_bunch},
            "deep dependency walk missed the shared logic link at the bottom of the graph");
}
// Checks cross-bunch link discovery on a dependency graph deeper than the stack.
// Called by the deep_shared_comb regression and the full Outline test.
// The graph must contain enough linked cells to reproduce the deep walk.

}

int main(int argc, char** argv)
{
    try {
        orderingChecksDetectCollapsedInterior();
        std::string selected = argc > 1 ? argv[1] : "all";
        if (selected == "directional" || selected == "all") {
            painted_timing_chains_become_taut_between_io_anchors();
        }
        if (selected == "100Kcells" || selected == "all") {
            branching_100kcells();
        }
        if (selected == "capacity" || selected == "all") {
            anchored_capacity_overflow_stays_near_preferred_tile();
            anchored_capacity_keeps_fixed_output_local();
        }
        if (selected == "memory" || selected == "all") {
            repeated_outline_reuses_occupancy_storage();
        }
        if (selected == "deep_bunch_traversal" || selected == "all") {
            deep_bunch_traversal_preserves_anchors();
        }
        if (selected == "deep_shared_comb" || selected == "all") {
            deep_graph_preserves_shared_comb_link();
        }
        require(selected == "directional" || selected == "100Kcells"
                    || selected == "capacity" || selected == "memory"
                    || selected == "deep_bunch_traversal" || selected == "deep_shared_comb" || selected == "all",
                "unknown outline puzzle case '" + selected + "'");
    }
    catch (const TestFailure& failure) {
        std::cerr << "outline_design_test: " << failure.message << '\n';
        return 1;
    }
    std::cout << "outline_design_test passed\n";
    return 0;
}
// Runs all Outline regressions or the case selected by CTest.
// Called by the outline_design_test executable.
