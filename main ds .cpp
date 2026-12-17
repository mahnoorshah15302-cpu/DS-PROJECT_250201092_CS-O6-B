#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>

// Compact core version: the same packet scheduling policy is implemented by
// three manually built structures: linked list, AVL tree, and binary min-heap.
// The scheduler key is (arrival time, priority, deadline, packet ID).

struct Packet {
	int id;
	int arrival_ms;
	int priority;       // 0 is the highest priority
	int deadline_ms;
	int transmission_ms;
};

bool before(const Packet& a, const Packet& b) {
	if (a.arrival_ms != b.arrival_ms) return a.arrival_ms < b.arrival_ms;
	if (a.priority != b.priority) return a.priority < b.priority;
	if (a.deadline_ms != b.deadline_ms) return a.deadline_ms < b.deadline_ms;
	return a.id < b.id;
}

// 1) Sorted singly linked list: insert O(n), peek/pop minimum O(1).
class ListScheduler {
	struct Node {
		Packet packet;
		Node* next;
		explicit Node(const Packet& p) : packet(p), next(nullptr) {}
	};
	Node* head_ = nullptr;

public:
	~ListScheduler() {
		while (head_) {
			Node* old = head_;
			head_ = head_->next;
			delete old;
		}
	}
	ListScheduler() = default;
	ListScheduler(const ListScheduler&) = delete;
	ListScheduler& operator=(const ListScheduler&) = delete;

	void insert(const Packet& p) {
		Node* node = new Node(p);
		if (!head_ || before(p, head_->packet)) {
			node->next = head_;
			head_ = node;
			return;
		}
		Node* cur = head_;
		while (cur->next && !before(p, cur->next->packet)) cur = cur->next;
		node->next = cur->next;
		cur->next = node;
	}
	bool empty() const { return head_ == nullptr; }
	Packet pop_min() {
		if (empty()) throw std::runtime_error("List is empty");
		Node* old = head_;
		Packet result = old->packet;
		head_ = old->next;
		delete old;
		return result;
	}
};

// 2) AVL tree: balanced BST; smallest packet is the leftmost node.
class AvlScheduler {
	struct Node {
		Packet packet;
		Node* left;
		Node* right;
		int height;
		explicit Node(const Packet& p) : packet(p), left(nullptr), right(nullptr), height(1) {}
	};
	Node* root_ = nullptr;

	static int height(Node* n) { return n ? n->height : 0; }
	static void update(Node* n) {
		n->height = 1 + std::max(height(n->left), height(n->right));
	}
	static int balance(Node* n) { return height(n->left) - height(n->right); }
	static Node* rotate_right(Node* y) {
		Node* x = y->left;
		Node* middle = x->right;
		x->right = y;
		y->left = middle;
		update(y);
		update(x);
		return x;
	}
	static Node* rotate_left(Node* x) {
		Node* y = x->right;
		Node* middle = y->left;
		y->left = x;
		x->right = middle;
		update(x);
		update(y);
		return y;
	}
	static Node* rebalance(Node* n) {
		if (!n) return nullptr;
		update(n);
		const int b = balance(n);
		if (b > 1) {
			if (balance(n->left) < 0) n->left = rotate_left(n->left);
			return rotate_right(n);
		}
		if (b < -1) {
			if (balance(n->right) > 0) n->right = rotate_right(n->right);
			return rotate_left(n);
		}
		return n;
	}
	static Node* insert_node(Node* n, const Packet& p) {
		if (!n) return new Node(p);
		if (before(p, n->packet)) n->left = insert_node(n->left, p);
		else n->right = insert_node(n->right, p);
		return rebalance(n);
	}
	static Node* remove_leftmost(Node* n) {
		if (!n->left) {
			Node* right = n->right;
			delete n;
			return right;
		}
		n->left = remove_leftmost(n->left);
		return rebalance(n);
	}
	static void destroy(Node* n) {
		if (!n) return;
		destroy(n->left);
		destroy(n->right);
		delete n;
	}

public:
	~AvlScheduler() { destroy(root_); }
	AvlScheduler() = default;
	AvlScheduler(const AvlScheduler&) = delete;
	AvlScheduler& operator=(const AvlScheduler&) = delete;

	void insert(const Packet& p) { root_ = insert_node(root_, p); }
	bool empty() const { return root_ == nullptr; }
	Packet pop_min() {
		if (empty()) throw std::runtime_error("AVL tree is empty");
		Node* smallest = root_;
		while (smallest->left) smallest = smallest->left;
		Packet result = smallest->packet;
		root_ = remove_leftmost(root_);
		return result;
	}
};

// 3) Binary min-heap: manually allocated array; no STL priority_queue/vector.
class HeapScheduler {
	Packet* items_;
	int size_ = 0;
	int capacity_;

	void swap_items(int a, int b) {
		Packet temp = items_[a];
		items_[a] = items_[b];
		items_[b] = temp;
	}

public:
	explicit HeapScheduler(int capacity = 100000)
		: items_(new Packet[capacity]), capacity_(capacity) {}
	~HeapScheduler() { delete[] items_; }
	HeapScheduler(const HeapScheduler&) = delete;
	HeapScheduler& operator=(const HeapScheduler&) = delete;

	bool empty() const { return size_ == 0; }
	void insert(const Packet& p) {
		if (size_ == capacity_) throw std::runtime_error("Heap capacity reached");
		int child = size_++;
		items_[child] = p;
		while (child > 0) {
			const int parent = (child - 1) / 2;
			if (!before(items_[child], items_[parent])) break;
			swap_items(child, parent);
			child = parent;
		}
	}
	Packet pop_min() {
		if (empty()) throw std::runtime_error("Heap is empty");
		Packet result = items_[0];
		items_[0] = items_[--size_];
		int parent = 0;
		while (true) {
			const int left = 2 * parent + 1;
			const int right = left + 1;
			int smallest = parent;
			if (left < size_ && before(items_[left], items_[smallest])) smallest = left;
			if (right < size_ && before(items_[right], items_[smallest])) smallest = right;
			if (smallest == parent) break;
			swap_items(parent, smallest);
			parent = smallest;
		}
		return result;
	}
};

constexpr std::array<Packet, 5> sample_packets{ {
	{101, 0, 2, 12, 4},
	{102, 1, 0, 8, 3},
	{103, 1, 1, 20, 2},
	{104, 3, 0, 10, 2},
	{105, 5, 2, 25, 3}
} };

// Insert the same packets and simulate them through any scheduler class.
template <typename Scheduler>
std::array<int, sample_packets.size()> run_demo(const char* name) {
	Scheduler scheduler;
	for (const Packet& p : sample_packets) scheduler.insert(p);

	std::array<int, sample_packets.size()> order{};
	int clock_ms = 0;
	int missed = 0;
	int total_wait = 0;

	std::cout << "\n" << name << "\n";
	std::cout << "ID  arrival  priority  start  finish  wait  deadline  result\n";
	for (std::size_t i = 0; i < order.size(); ++i) {
		const Packet p = scheduler.pop_min();
		order[i] = p.id;
		const int start = std::max(clock_ms, p.arrival_ms);
		const int finish = start + p.transmission_ms;
		const int wait = start - p.arrival_ms;
		const bool late = finish > p.deadline_ms;
		std::cout << p.id << "   " << p.arrival_ms << "        " << p.priority
			<< "         " << start << "      " << finish << "       " << wait
			<< "     " << p.deadline_ms << "        " << (late ? "MISSED" : "OK") << '\n';
		clock_ms = finish;
		total_wait += wait;
		missed += late ? 1 : 0;
	}
	std::cout << "Missed deadlines: " << missed
		<< " | Average wait: " << (static_cast<double>(total_wait) / order.size())
		<< " ms\n";
	return order;
}

int main() {
	const auto list_order = run_demo<ListScheduler>("Sorted linked list");
	const auto avl_order = run_demo<AvlScheduler>("AVL tree");
	const auto heap_order = run_demo<HeapScheduler>("Binary min-heap");

	if (list_order != avl_order || list_order != heap_order) {
		std::cerr << "ERROR: schedulers produced different packet orders.\n";
		return 1;
	}
	std::cout << "\nPASS: all three structures produced the same schedule.\n";
	return 0;
}
