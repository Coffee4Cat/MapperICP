#pragma once
#include <vector>
#include <array>

template <typename T>
class Grid {
private:
    std::vector<T> grid;
    std::array<int, 2> shape;
public:
    Grid(const std::array<int, 2>& shape);
    int index(const std::array<int, 2>& coordinates);
    T& getElementByCoordinates(const std::array<int, 2>& coordinates);
};