#include "maze.hpp"

uint16_t Maze::index(uint8_t x, uint8_t y)
{
    return static_cast<uint16_t>(y) * SIZE + x;
}

uint8_t Maze::directionBit(MazeDirection dir)
{
    return static_cast<uint8_t>(0x01u << static_cast<uint8_t>(dir));
}

MazeDirection Maze::opposite(MazeDirection dir)
{
    return static_cast<MazeDirection>((static_cast<uint8_t>(dir) + 2u) & 0x03u);
}

Maze::Maze()
{
    reset();
}

void Maze::reset()
{
    for (uint16_t i = 0; i < 256; ++i)
    {
        walls_[i] = 0;
        known_[i] = 0;
        visits_[i] = 0;
        distances_[i] = UNREACHABLE;
        bfsQueue_[i] = 0;
    }

    // Only outer boundaries are known at startup. Unknown inner walls
    // are treated as open until the IR sensors observe them.
    for (uint8_t i = 0; i < SIZE; ++i)
    {
        setWall(i, 0, MazeDirection::South, true);
        setWall(i, SIZE - 1, MazeDirection::North, true);
        setWall(0, i, MazeDirection::West, true);
        setWall(SIZE - 1, i, MazeDirection::East, true);
    }

    floodFill();
}

bool Maze::neighbor(uint8_t x, uint8_t y, MazeDirection dir,
                    uint8_t& nextX, uint8_t& nextY) const
{
    if (x >= SIZE || y >= SIZE)
        return false;

    nextX = x;
    nextY = y;
    switch (dir)
    {
    case MazeDirection::North:
        if (y == SIZE - 1) return false;
        ++nextY;
        break;
    case MazeDirection::East:
        if (x == SIZE - 1) return false;
        ++nextX;
        break;
    case MazeDirection::South:
        if (y == 0) return false;
        --nextY;
        break;
    case MazeDirection::West:
        if (x == 0) return false;
        --nextX;
        break;
    }
    return true;
}

void Maze::setWall(uint8_t x, uint8_t y, MazeDirection dir, bool present)
{
    if (x >= SIZE || y >= SIZE)
        return;

    uint8_t nextX = 0, nextY = 0;
    const bool inside = neighbor(x, y, dir, nextX, nextY);
    if (!inside)
        present = true; // Never erase a physical outer boundary.

    const uint8_t mask = directionBit(dir);
    const uint16_t here = index(x, y);
    known_[here] |= mask;
    if (present)
        walls_[here] |= mask;
    else
        walls_[here] &= static_cast<uint8_t>(~mask);

    if (inside)
    {
        const uint8_t otherMask = directionBit(opposite(dir));
        const uint16_t other = index(nextX, nextY);
        known_[other] |= otherMask;
        if (present)
            walls_[other] |= otherMask;
        else
            walls_[other] &= static_cast<uint8_t>(~otherMask);
    }
}

void Maze::observe(uint8_t x, uint8_t y, MazeDirection heading,
                   bool leftWall, bool frontWall, bool rightWall)
{
    if (x >= SIZE || y >= SIZE)
        return;

    const uint8_t headingIndex = static_cast<uint8_t>(heading);
    const MazeDirection left = static_cast<MazeDirection>((headingIndex + 3u) & 0x03u);
    const MazeDirection right = static_cast<MazeDirection>((headingIndex + 1u) & 0x03u);

    setWall(x, y, left, leftWall);
    setWall(x, y, heading, frontWall);
    setWall(x, y, right, rightWall);

    uint8_t& count = visits_[index(x, y)];
    if (count != 0xFF)
        ++count;
}

void Maze::floodFill()
{
    for (uint16_t i = 0; i < 256; ++i)
        distances_[i] = UNREACHABLE;

    uint16_t head = 0;
    uint16_t tail = 0;
    for (uint8_t y = 7; y <= 8; ++y)
    {
        for (uint8_t x = 7; x <= 8; ++x)
        {
            const uint16_t cell = index(x, y);
            distances_[cell] = 0;
            bfsQueue_[tail++] = cell;
        }
    }

    // Breadth-first search from the goal. Every cell enters the queue once.
    while (head < tail)
    {
        const uint16_t here = bfsQueue_[head++];
        const uint8_t x = static_cast<uint8_t>(here % SIZE);
        const uint8_t y = static_cast<uint8_t>(here / SIZE);

        for (uint8_t d = 0; d < 4; ++d)
        {
            const MazeDirection dir = static_cast<MazeDirection>(d);
            uint8_t nextX = 0, nextY = 0;
            if (hasWall(x, y, dir) || !neighbor(x, y, dir, nextX, nextY))
                continue;

            const uint16_t next = index(nextX, nextY);
            if (distances_[next] != UNREACHABLE)
                continue;

            distances_[next] = static_cast<uint16_t>(distances_[here] + 1);
            bfsQueue_[tail++] = next;
        }
    }
}

bool Maze::chooseNext(const MazePosition& pose, MazeDirection& next) const
{
    if (pose.x >= SIZE || pose.y >= SIZE || isGoal(pose.x, pose.y))
        return false;

    const uint16_t hereDistance = distance(pose.x, pose.y);
    if (hereDistance == UNREACHABLE)
        return false;

    bool found = false;
    uint16_t bestDistance = UNREACHABLE;
    uint8_t bestVisits = 0xFF;
    uint8_t bestTurns = 0xFF;

    for (uint8_t d = 0; d < 4; ++d)
    {
        const MazeDirection candidate = static_cast<MazeDirection>(d);
        uint8_t nx = 0, ny = 0;
        if (hasWall(pose.x, pose.y, candidate) ||
            !neighbor(pose.x, pose.y, candidate, nx, ny))
            continue;

        const uint16_t candidateDistance = distance(nx, ny);
        if (candidateDistance >= hereDistance)
            continue;

        const uint8_t candidateVisits = visits(nx, ny);
        const uint8_t difference = static_cast<uint8_t>(
            (d + 4u - static_cast<uint8_t>(pose.heading)) & 0x03u);
        const uint8_t turns = (difference == 0) ? 0 : (difference == 2 ? 2 : 1);

        // Distance first; for ties prefer an unvisited cell, then fewer turns.
        if (!found || candidateDistance < bestDistance ||
            (candidateDistance == bestDistance && candidateVisits < bestVisits) ||
            (candidateDistance == bestDistance && candidateVisits == bestVisits &&
             turns < bestTurns))
        {
            found = true;
            bestDistance = candidateDistance;
            bestVisits = candidateVisits;
            bestTurns = turns;
            next = candidate;
        }
    }
    return found;
}

bool Maze::isGoal(uint8_t x, uint8_t y) const
{
    return (x == 7 || x == 8) && (y == 7 || y == 8);
}

bool Maze::hasWall(uint8_t x, uint8_t y, MazeDirection dir) const
{
    if (x >= SIZE || y >= SIZE)
        return true;
    return (walls_[index(x, y)] & directionBit(dir)) != 0;
}

bool Maze::isKnown(uint8_t x, uint8_t y, MazeDirection dir) const
{
    if (x >= SIZE || y >= SIZE)
        return false;
    return (known_[index(x, y)] & directionBit(dir)) != 0;
}

uint16_t Maze::distance(uint8_t x, uint8_t y) const
{
    if (x >= SIZE || y >= SIZE)
        return UNREACHABLE;
    return distances_[index(x, y)];
}

uint8_t Maze::visits(uint8_t x, uint8_t y) const
{
    if (x >= SIZE || y >= SIZE)
        return 0;
    return visits_[index(x, y)];
}
