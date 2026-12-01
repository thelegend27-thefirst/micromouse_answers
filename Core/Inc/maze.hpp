#pragma once

#include <stdint.h>

// North is positive Y. The mouse starts at (0,0) facing North.
enum class MazeDirection : uint8_t
{
    North = 0,
    East  = 1,
    South = 2,
    West  = 3
};

struct MazePosition
{
    uint8_t x;
    uint8_t y;
    MazeDirection heading;
};

class Maze
{
public:
    static constexpr uint8_t SIZE = 16;
    static constexpr uint16_t UNREACHABLE = 0xFFFF;

    Maze();

    /*
    @brief Clears the maze and adds all outer boundary walls
    @param none
    @return none
    */
    void reset();

    /*
    @brief Stores left, front, and right walls measured at a cell center
    @param x X coordinate of the current cell
    @param y Y coordinate of the current cell
    @param heading Direction the mouse is facing
    @param leftWall Whether a wall is on the left
    @param frontWall Whether a wall is in front
    @param rightWall Whether a wall is on the right
    @return none
    */
    void observe(uint8_t x, uint8_t y, MazeDirection heading,
                 bool leftWall, bool frontWall, bool rightWall);

    /*
    @brief Recalculates shortest distances from all four center goal cells
    @param none
    @return none
    */
    void floodFill();

    /*
    @brief Chooses the next open neighbor with a lower flood-fill distance
    @param pose Current location and heading
    @param next Direction to move next (output)
    @return true if there is a route toward the center
    */
    bool chooseNext(const MazePosition& pose, MazeDirection& next) const;

    /*
    @brief Gets the adjacent cell in a direction
    @param x Current X coordinate
    @param y Current Y coordinate
    @param dir Travel direction
    @param nextX Adjacent X (output)
    @param nextY Adjacent Y (output)
    @return true if the adjacent cell is inside the maze
    */
    bool neighbor(uint8_t x, uint8_t y, MazeDirection dir,
                  uint8_t& nextX, uint8_t& nextY) const;

    bool isGoal(uint8_t x, uint8_t y) const;
    bool hasWall(uint8_t x, uint8_t y, MazeDirection dir) const;
    bool isKnown(uint8_t x, uint8_t y, MazeDirection dir) const;
    uint16_t distance(uint8_t x, uint8_t y) const;
    uint8_t visits(uint8_t x, uint8_t y) const;

private:
    static uint16_t index(uint8_t x, uint8_t y);
    static uint8_t directionBit(MazeDirection dir);
    static MazeDirection opposite(MazeDirection dir);
    void setWall(uint8_t x, uint8_t y, MazeDirection dir, bool present);

    uint8_t walls_[256];
    uint8_t known_[256];
    uint8_t visits_[256];
    uint16_t distances_[256];
    uint16_t bfsQueue_[256]; // Static storage, no heap or task-stack allocations.
};
