#include "mappericp_core/Grid.hpp"
#include <stdexcept>


template <typename T>
Grid<T>::Grid(const std::array<int, 2>& shape) : shape(shape), grid(shape[0] * shape[1]) {}


template <typename T>
int Grid<T>::index(const std::array<int, 2>& coordinates) {
    if((coordinates[0] < 0 || coordinates[0] >= shape[0]) || (coordinates[1] < 0 || coordinates[1] >= shape[1]))
        throw std::out_of_range("[GRID] coordinates out of legal range");
    return shape[0] * coordinates[0] + coordinates[1]
}


template <typename T>
T& getElementByCoordinates(const std::array<int, 2>& coordinates) {
    return grid.at(this->index(coordinates));
}
