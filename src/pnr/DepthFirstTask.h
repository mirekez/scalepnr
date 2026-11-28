#pragma once

#include <coroutine>
#include <exception>
#include <utility>
#include <vector>

namespace pnr {

// Run recursive graph visits in depth-first order with suspended frames on
// the heap. Each parent resumes after its child returns, even for a graph
// whose discovery depth is much greater than its individual timing paths.
template <typename Result>
class DepthFirstTask {
public:
    struct promise_type;
    using Handle = std::coroutine_handle<promise_type>;
    struct promise_type {
        Handle child{};
        Result result{};
        std::exception_ptr error;
        DepthFirstTask get_return_object() { return DepthFirstTask{Handle::from_promise(*this)}; }
        std::suspend_always initial_suspend() noexcept { return {}; }
        std::suspend_always final_suspend() noexcept { return {}; }
        void return_value(Result value) noexcept { result = value; }
        void unhandled_exception() noexcept { error = std::current_exception(); }
    };
    explicit DepthFirstTask(Handle handle) : handle_(handle) {}
    DepthFirstTask(const DepthFirstTask&) = delete;
    DepthFirstTask(DepthFirstTask&& other) noexcept : handle_(std::exchange(other.handle_, {})) {}
    ~DepthFirstTask() { if (handle_) handle_.destroy(); }
    bool await_ready() const noexcept { return false; }
    void await_suspend(Handle parent) noexcept { parent.promise().child = handle_; }
    Result await_resume() const {
        if (handle_.promise().error) std::rethrow_exception(handle_.promise().error);
        return handle_.promise().result;
    }
    Result run() {
        handle_.resume();
        if (handle_.done()) return await_resume();
        std::vector<Handle> pending{handle_};
        pending.push_back(handle_.promise().child);
        while (!pending.empty()) {
            Handle current = pending.back();
            if (current.done()) { pending.pop_back(); continue; }
            current.promise().child = {};
            current.resume();
            if (auto child = current.promise().child) pending.push_back(child);
        }
        return await_resume();
    }
    // Visits each suspended child before resuming its parent.
    // Called by the top-level Estimate and Outline graph walks.
    // A child can suspend again, so work must continue until the stack is empty.
private:
    Handle handle_;
};

} // namespace pnr
