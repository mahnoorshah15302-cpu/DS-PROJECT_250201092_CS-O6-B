#include <algorithm>
#include <iostream>
#include <stdexcept>

// Version 2: same three custom schedulers, but packets are entered at runtime.
// The scheduler key is (arrival time, priority, deadline, packet ID).

constexpr int MAX_PACKETS = 100;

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

// 1) Sorted singly linked list: insert O(n), pop minimum O(1).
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

// 2) AVL tree: balanced BST; the smallest packet is the leftmost node.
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

// 3) Binary min-heap stored in a manually allocated array.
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
	explicit HeapScheduler(int capacity = MAX_PACKETS)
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

template <typename Scheduler>
void run_demo(const char* name, const Packet packets[], int count, int order[]) {
	Scheduler scheduler;
	for (int i = 0; i < count; ++i) scheduler.insert(packets[i]);

	int clock_ms = 0;
	int missed = 0;
	int total_wait = 0;

	std::cout << "\n" << name << "\n";
	std::cout << "ID  arrival  priority  start  finish  wait  deadline  result\n";
	for (int i = 0; i < count; ++i) {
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
		<< " | Average wait: " << (static_cast<double>(total_wait) / count)
		<< " ms\n";
}

int main() {
	Packet packets[MAX_PACKETS];
	int list_order[MAX_PACKETS]{};
	int avl_order[MAX_PACKETS]{};
	int heap_order[MAX_PACKETS]{};

	int count = 0;
	std::cout << "How many packets (1-" << MAX_PACKETS << ")? ";
	if (!(std::cin >> count) || count < 1 || count > MAX_PACKETS) {
		std::cerr << "Please enter a packet count from 1 to " << MAX_PACKETS << ".\n";
		return 1;
	}

	std::cout << "For each packet, enter: ID arrival_ms priority deadline_ms transmission_ms\n";
	for (int i = 0; i < count; ++i) {
		std::cout << "Packet " << (i + 1) << ": ";
		Packet& p = packets[i];
		if (!(std::cin >> p.id >> p.arrival_ms >> p.priority >> p.deadline_ms >> p.transmission_ms)) {
			std::cerr << "Invalid input. Enter five whole numbers for every packet.\n";
			return 1;
		}
		if (p.arrival_ms < 0 || p.priority < 0 || p.priority > 7 ||
			p.deadline_ms < p.arrival_ms || p.transmission_ms <= 0) {
			std::cerr << "Invalid packet: arrival >= 0, priority 0-7, deadline >= arrival, transmission > 0.\n";
			return 1;
		}
		for (int j = 0; j < i; ++j) {
			if (packets[j].id == p.id) {
				std::cerr << "Packet IDs must be unique.\n";
				return 1;
			}
		}
	}

	run_demo<ListScheduler>("Sorted linked list", packets, count, list_order);
	run_demo<AvlScheduler>("AVL tree", packets, count, avl_order);
	run_demo<HeapScheduler>("Binary min-heap", packets, count, heap_order);

	for (int i = 0; i < count; ++i) {
		if (list_order[i] != avl_order[i] || list_order[i] != heap_order[i]) {
			std::cerr << "ERROR: schedulers produced different packet orders.\n";
			return 1;
		}
	}
	std::cout << "\nPASS: all three structures produced the same schedule.\n";
	return 0;
}
