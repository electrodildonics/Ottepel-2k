// moving_average.h
#ifndef MOVING_AVERAGE_H
#define MOVING_AVERAGE_H

#include <Arduino.h>
#include <stddef.h>

/**
 * @brief Simple moving average over a fixed-size ring buffer.
 *
 * The window size N is a compile-time constant, so the buffer is a plain
 * member array: no heap allocation, no ownership and therefore no need for
 * custom copy/move semantics.
 *
 * @tparam N Size of the averaging window (number of stored values), must be > 0.
 */
template <size_t N>
class MovingAverage {
    static_assert(N > 0, "MovingAverage window size must be greater than 0");

private:
    float buffer[N] = {0.0f};   // ring buffer of stored values
    float sum = 0.0f;           // current sum of the elements in the buffer
    size_t index = 0;           // current write position
    size_t count = 0;           // how many values have been added so far (until the buffer is full)

public:
    /**
     * @brief Adds a new value to the window and returns the averaged value.
     *
     * @param newValue New value to add to the window.
     * @return Average over the current contents of the window.
     */
    // Add a new value, get the filtered result
    float addValue(float newValue) {
        // While the buffer is not yet full, increment count
        if (count < N) {
            count++;
        } else {
            // Once full, subtract the oldest value from the sum
            sum -= buffer[index];
        }
        // Store the new value
        buffer[index] = newValue;
        sum += newValue;
        // Advance the pointer (ring buffer)
        index = (index + 1) % N;
        // Return the average
        return sum / (float)count;
    }

    /**
     * @brief Clears the buffer and zeroes the accumulated sum.
     */
    // Reset the filter (clear the buffer and the sum)
    void reset() {
        sum = 0.0f;
        index = 0;
        count = 0;
        memset(buffer, 0, sizeof(buffer));
    }

    /**
     * @brief Returns the current average without adding a new value.
     *
     * @return Average over the window; 0 if no values have been added yet.
     */
    // Get the current filtered value without adding a new one
    float getValue() const {
        if (count == 0) return 0.0f;
        return sum / (float)count;
    }
};

#endif
