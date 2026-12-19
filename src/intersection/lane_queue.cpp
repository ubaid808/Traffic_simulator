// lane_queue.cpp - ring buffer of waiting vehicles (Module 1)
#include "intersection.h"

bool LaneQueue::pushBack(const Vehicle &v)
{
    if (len_ == CAPACITY) return false;
    q_[(head_ + len_) % CAPACITY] = v;
    if (++len_ > maxLen_) maxLen_ = len_;
    return true;
}

bool LaneQueue::pushFront(const Vehicle &v)
{
    if (len_ == CAPACITY) return false;
    head_ = (head_ + CAPACITY - 1) % CAPACITY;
    q_[head_] = v;
    if (++len_ > maxLen_) maxLen_ = len_;
    return true;
}

bool LaneQueue::pop(Vehicle &v)
{
    if (len_ == 0) return false;
    v = q_[head_];
    head_ = (head_ + 1) % CAPACITY;
    len_--;
    return true;
}
