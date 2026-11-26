#pragma once
#include <vector>
#include <array>
#include <stdexcept>

// Save grid as std::vector
// Index it like np.array

template <typename T>
class Grid {
private:
    std::vector<T> grid;
    std::array<int, 2> shape;
public:
    Grid(const std::array<int, 2>& shape);
    int index(const std::array<int, 2>& coordinates) const;
    T& getElementByCoordinates(const std::array<int, 2>& coordinates);
    const T& getElementByCoordinates(const std::array<int, 2>& coordinates) const;
    const std::array<int, 2>& getShape() const { return shape; }
};


template <typename T>
Grid<T>::Grid(const std::array<int, 2>& shape) : grid(shape[0] * shape[1]), shape(shape) {}


template <typename T>
int Grid<T>::index(const std::array<int, 2>& coordinates) const {
    if((coordinates[0] < 0 || coordinates[0] >= shape[0]) || (coordinates[1] < 0 || coordinates[1] >= shape[1]))
        throw std::out_of_range("[GRID] coordinates out of legal range");
    return shape[1] * coordinates[0] + coordinates[1];
}


template <typename T>
T& Grid<T>::getElementByCoordinates(const std::array<int, 2>& coordinates) {
    return grid.at(this->index(coordinates));
}


template <typename T>
const T& Grid<T>::getElementByCoordinates(const std::array<int, 2>& coordinates) const {
    return grid.at(this->index(coordinates));
}
