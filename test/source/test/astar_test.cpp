#include "astar/astar.hpp"

#include "gtest/gtest.h"

TEST(AStar, basic_path_1) {
    int mapWidth = 4;
    int mapHeight = 4;
    AStar::AStar pathFinder;
    pathFinder.setHeuristic(AStar::Heuristic::euclidean);
    pathFinder.setDiagonalMovement(true);

    AStar::Vec2i source(0, 0);
    AStar::Vec2i target(mapWidth - 1, mapHeight - 1);

    std::function<bool(AStar::Vec2i)> isWalkable = [&pathFinder](AStar::Vec2i pos) {
        if (pos.x < 0 || pos.x >= 4 || pos.y < 0 || pos.y >= 4) {
            return false;
        }
        return true;
    };

    std::cout << "AStar::AStar pathFinder;" << std::endl;
    auto path = pathFinder.findPath(source, target, {mapWidth, mapHeight}, isWalkable);

    

    EXPECT_EQ(path.size(), 4);

    for (size_t i = 0; i < path.size(); i++) {
        EXPECT_EQ(path[i].x, path.size() - i - 1);
        EXPECT_EQ(path[i].y, path.size() - i - 1);
    }
}

TEST(AStar, basic_path_2) {
    int mapWidth = 10;
    int mapHeight = 10;
    AStar::AStar pathFinder;
    pathFinder.setHeuristic(AStar::Heuristic::euclidean);
    pathFinder.setDiagonalMovement(true);

    AStar::Vec2i source(0, 0);
    AStar::Vec2i target(mapWidth - 1, mapHeight - 1);

    std::function<bool(AStar::Vec2i)> isWalkable = [&pathFinder](AStar::Vec2i pos) {
        if (pos.x < 0 || pos.x >= 10 || pos.y < 0 || pos.y >= 10) {
            return false;
        }
        return true;
    };

    auto path = pathFinder.findPath(source, target, {mapWidth, mapHeight}, isWalkable);

    EXPECT_EQ(path.size(), 10);

    for (size_t i = 0; i < path.size(); i++) {
        EXPECT_EQ(path[i].x, path.size() - i - 1);
        EXPECT_EQ(path[i].y, path.size() - i - 1);
    }
}

TEST(AStar, basic_diagonal_path_wrong_1) {
    int mapWidth = 10;
    int mapHeight = 10;
    AStar::AStar pathFinder;
    pathFinder.setHeuristic(AStar::Heuristic::euclidean);
    pathFinder.setDiagonalMovement(true);

    AStar::Vec2i source(0, 0);
    AStar::Vec2i target(19, 19);

    std::function<bool(AStar::Vec2i)> isWalkable = [&pathFinder](AStar::Vec2i pos) {
        if (pos.x < 0 || pos.x >= 10 || pos.y < 0 || pos.y >= 10) {
            return false;
        }
        return true;
    };

    auto path = pathFinder.findPath(source, target, {10, 10}, isWalkable);

    EXPECT_EQ(path.size(), 0);
}

TEST(AStar, basic_diagonal_path_wrong_2) {
    int mapWidth = 10;
    int mapHeight = 10;
    AStar::AStar pathFinder;
    pathFinder.setHeuristic(AStar::Heuristic::euclidean);
    pathFinder.setDiagonalMovement(true);

    std::function<bool(AStar::Vec2i)> isWalkable = [&pathFinder](AStar::Vec2i pos) {
        if (pos.x < 0 || pos.x >= 10 || pos.y < 0 || pos.y >= 10) {
            return false;
        }
        if ((pos.x == 0 && pos.y == 1) || (pos.x == 1 && pos.y == 1) || (pos.x == 1 && pos.y == 0)) {
            return false;
        }
        return true;
    };

    AStar::Vec2i source(0, 0);
    AStar::Vec2i target(9, 9);

    auto path = pathFinder.findPath(source, target, {10, 10}, isWalkable);

    EXPECT_EQ(path.size(), 0);
}

auto main(int argc, char** argv) -> int {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
