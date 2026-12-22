#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

// Scaling step: generate/load up to 100,000 packets and run the same simulation
// through three manually implemented priority schedulers.
constexpr int MAX_PACKETS = 100000;
constexpr std::uint64_t LINK_MBPS = 1000;

struct Packet {
	std::uint32_t id;
	std::uint64_t arrival_ns;
	std::uint32_t size_bytes;
	int priority; // 0 is highest
	std::uint32_t flow_id;
	std::uint64_t deadline_ns;
};

// One shared total order is important: every structure must schedule packets
// according to exactly the same rule.
bool before(const Packet& a, const Packet& b) {
	if (a.arrival_ns != b.arrival_ns) return a.arrival_ns < b.arrival_ns;
	if (a.priority != b.priority) return a.priority < b.priority;
	if (a.deadline_ns != b.deadline_ns) return a.deadline_ns < b.deadline_ns;
	return a.id < b.id;
}

// A small custom hash set used only to reject duplicate packet IDs while
// reading the file. It is not used to implement any scheduler.
class IdChecker {
	static constexpr std::size_t TABLE_SIZE = 262144; // power of two; < 50% full at 100k
	std::uint32_t* keys_ = new std::uint32_t[TABLE_SIZE]{};
	bool* occupied_ = new bool[TABLE_SIZE] {};
public:
	~IdChecker() { delete[] keys_; delete[] occupied_; }
	IdChecker() = default;
	IdChecker(const IdChecker&) = delete;
	IdChecker& operator=(const IdChecker&) = delete;

	bool insert(std::uint32_t id) {
		std::size_t slot = (static_cast<std::uint64_t>(id) * 2654435761ULL) & (TABLE_SIZE - 1);
		while (occupied_[slot]) {
			if (keys_[slot] == id) return false;
			slot = (slot + 1) & (TABLE_SIZE - 1);
		}
		occupied_[slot] = true;
		keys_[slot] = id;
		return true;
	}
};

bool parse_unsigned(const std::string& text, std::uint64_t& value) {
	if (text.empty() || text[0] == '-') return false;
	std::stringstream input(text);
	unsigned long long temporary;
	char extra;
	if (!(input >> temporary) || (input >> extra)) return false;
	value = static_cast<std::uint64_t>(temporary);
	return true;
}

bool parse_packet_row(const std::string& line, Packet& packet) {
	std::stringstream row(line);
	std::string fields[6];
	for (int i = 0; i < 6; ++i) {
		if (!std::getline(row, fields[i], ',')) return false;
	}
	std::string extra;
	if (std::getline(row, extra, ',')) return false;

	std::uint64_t v[6];
	for (int i = 0; i < 6; ++i) {
		if (!parse_unsigned(fields[i], v[i])) return false;
	}
	if (v[0] > std::numeric_limits<std::uint32_t>::max() ||
		v[2] == 0 || v[2] > std::numeric_limits<std::uint32_t>::max() ||
		v[3] > 7 || v[4] > std::numeric_limits<std::uint32_t>::max() ||
		v[5] < v[1]) return false;

	packet = { static_cast<std::uint32_t>(v[0]), v[1],
			  static_cast<std::uint32_t>(v[2]), static_cast<int>(v[3]),
			  static_cast<std::uint32_t>(v[4]), v[5] };
	return true;
}

bool load_csv(const std::string& path, Packet* packets, int& count) {
	std::ifstream file(path.c_str());
	if (!file) {
		std::cerr << "Could not open CSV: " << path << '\n';
		return false;
	}

	IdChecker ids;
	std::string line;
	int line_number = 0;
	while (std::getline(file, line)) {
		++line_number;
		if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
		if (count == 0 && line.find("packet_id,") == 0) continue; // CSV header
		if (count == MAX_PACKETS) {
			std::cerr << "This learning step supports at most " << MAX_PACKETS << " records.\n";
			return false;
		}

		Packet packet{};
		if (!parse_packet_row(line, packet)) {
			std::cerr << "Invalid CSV row " << line_number
				<< ". Required: packet_id,arrival_time_ns,size_bytes,priority,flow_id,deadline_ns\n";
			return false;
		}
		if (!ids.insert(packet.id)) {
			std::cerr << "Duplicate packet ID at CSV row " << line_number << ".\n";
			return false;
		}
		packets[count++] = packet;
	}
	if (count == 0) {
		std::cerr << "CSV has no packet records.\n";
		return false;
	}
	return true;
}

// 1) Sorted singly linked list. Insertion is O(n) in general, but appending a
// packet later than the current tail is O(1). The generated dataset is ordered
// by arrival time, making this fast path useful without changing correctness.
class ListScheduler {
	struct Node {
		Packet packet;
		Node* next;
		explicit Node(const Packet& p) : packet(p), next(nullptr) {}
	};
	Node* head_ = nullptr;
	Node* tail_ = nullptr;
	int size_ = 0;
public:
	~ListScheduler() {
		while (head_) { Node* old = head_; head_ = head_->next; delete old; }
	}
	ListScheduler() = default;
	ListScheduler(const ListScheduler&) = delete;
	ListScheduler& operator=(const ListScheduler&) = delete;

	void insert(const Packet& p) {
		Node* node = new Node(p);
		if (!head_) { head_ = tail_ = node; ++size_; return; }
		if (!before(p, tail_->packet)) { tail_->next = node; tail_ = node; ++size_; return; }
		if (before(p, head_->packet)) { node->next = head_; head_ = node; ++size_; return; }
		Node* current = head_;
		while (current->next && !before(p, current->next->packet)) current = current->next;
		node->next = current->next;
		current->next = node;
		if (!node->next) tail_ = node;
		++size_;
	}
	int size() const { return size_; }
	std::uint64_t memory_bytes() const {
		return static_cast<std::uint64_t>(size_) * sizeof(Node);
	}
	bool find_id(std::uint32_t id) const {
		for (Node* current = head_; current; current = current->next)
			if (current->packet.id == id) return true;
		return false;
	}
	bool cancel_id(std::uint32_t id) {
		Node* previous = nullptr;
		Node* current = head_;
		while (current && current->packet.id != id) {
			previous = current;
			current = current->next;
		}
		if (!current) return false;
		if (previous) previous->next = current->next;
		else head_ = current->next;
		if (tail_ == current) tail_ = previous;
		delete current;
		--size_;
		return true;
	}
	const Packet& peek_min() const {
		if (!head_) throw std::runtime_error("List is empty");
		return head_->packet;
	}
	Packet pop_min() {
		if (!head_) throw std::runtime_error("List is empty");
		Node* old = head_;
		Packet result = old->packet;
		head_ = old->next;
		if (!head_) tail_ = nullptr;
		delete old;
		--size_;
		return result;
	}
};

// 2) AVL tree. Height is maintained after insertion/deletion and rotations.
class AvlScheduler {
	struct Node {
		Packet packet;
		Node* left;
		Node* right;
		int height;
		explicit Node(const Packet& p) : packet(p), left(nullptr), right(nullptr), height(1) {}
	};
	Node* root_ = nullptr;
	int size_ = 0;
	static int height(Node* n) { return n ? n->height : 0; }
	static void update(Node* n) { n->height = 1 + std::max(height(n->left), height(n->right)); }
	static int balance(Node* n) { return height(n->left) - height(n->right); }
	static Node* rotate_right(Node* y) {
		Node* x = y->left; Node* middle = x->right; x->right = y; y->left = middle;
		update(y); update(x); return x;
	}
	static Node* rotate_left(Node* x) {
		Node* y = x->right; Node* middle = y->left; y->left = x; x->right = middle;
		update(x); update(y); return y;
	}
	static Node* rebalance(Node* n) {
		if (!n) return nullptr;
		update(n);
		int b = balance(n);
		if (b > 1) { if (balance(n->left) < 0) n->left = rotate_left(n->left); return rotate_right(n); }
		if (b < -1) { if (balance(n->right) > 0) n->right = rotate_right(n->right); return rotate_left(n); }
		return n;
	}
	static Node* insert_node(Node* n, const Packet& p) {
		if (!n) return new Node(p);
		if (before(p, n->packet)) n->left = insert_node(n->left, p);
		else n->right = insert_node(n->right, p);
		return rebalance(n);
	}
	static Node* remove_leftmost(Node* n) {
		if (!n->left) { Node* right = n->right; delete n; return right; }
		n->left = remove_leftmost(n->left); return rebalance(n);
	}
	static void destroy(Node* n) { if (n) { destroy(n->left); destroy(n->right); delete n; } }
	static Node* find_id_node(Node* n, std::uint32_t id) {
		if (!n) return nullptr;
		if (n->packet.id == id) return n;
		Node* found = find_id_node(n->left, id);
		return found ? found : find_id_node(n->right, id);
	}
	static Node* erase_key(Node* n, const Packet& key, bool& erased) {
		if (!n) return nullptr;
		if (before(key, n->packet)) n->left = erase_key(n->left, key, erased);
		else if (before(n->packet, key)) n->right = erase_key(n->right, key, erased);
		else {
			erased = true;
			if (!n->left || !n->right) {
				Node* child = n->left ? n->left : n->right;
				delete n;
				return child;
			}
			Node* successor = n->right;
			while (successor->left) successor = successor->left;
			n->packet = successor->packet;
			bool successor_removed = false;
			n->right = erase_key(n->right, successor->packet, successor_removed);
		}
		return rebalance(n);
	}
public:
	~AvlScheduler() { destroy(root_); }
	AvlScheduler() = default;
	AvlScheduler(const AvlScheduler&) = delete;
	AvlScheduler& operator=(const AvlScheduler&) = delete;
	void insert(const Packet& p) { root_ = insert_node(root_, p); ++size_; }
	int size() const { return size_; }
	std::uint64_t memory_bytes() const {
		return static_cast<std::uint64_t>(size_) * sizeof(Node);
	}
	bool find_id(std::uint32_t id) const { return find_id_node(root_, id) != nullptr; }
	bool cancel_id(std::uint32_t id) {
		Node* found = find_id_node(root_, id);
		if (!found) return false;
		const Packet key = found->packet;
		bool erased = false;
		root_ = erase_key(root_, key, erased);
		if (erased) --size_;
		return erased;
	}
	Packet peek_min() const {
		if (!root_) throw std::runtime_error("AVL tree is empty");
		Node* smallest = root_;
		while (smallest->left) smallest = smallest->left;
		return smallest->packet;
	}
	Packet pop_min() {
		if (!root_) throw std::runtime_error("AVL tree is empty");
		Node* smallest = root_; while (smallest->left) smallest = smallest->left;
		Packet result = smallest->packet; root_ = remove_leftmost(root_); --size_; return result;
	}
};

// 3) Manually managed binary min-heap array.
class HeapScheduler {
	Packet* items_ = new Packet[MAX_PACKETS];
	int size_ = 0;
	void swap_items(int a, int b) { Packet t = items_[a]; items_[a] = items_[b]; items_[b] = t; }
	int find_index(std::uint32_t id) const {
		for (int i = 0; i < size_; ++i) if (items_[i].id == id) return i;
		return -1;
	}
	void remove_index(int index) {
		--size_;
		if (index == size_) return;
		items_[index] = items_[size_];
		if (index > 0 && before(items_[index], items_[(index - 1) / 2])) {
			int child = index;
			while (child > 0) {
				int parent = (child - 1) / 2;
				if (!before(items_[child], items_[parent])) break;
				swap_items(child, parent);
				child = parent;
			}
		}
		else {
			int parent = index;
			while (true) {
				int left = 2 * parent + 1, right = left + 1, smallest = parent;
				if (left < size_ && before(items_[left], items_[smallest])) smallest = left;
				if (right < size_ && before(items_[right], items_[smallest])) smallest = right;
				if (smallest == parent) break;
				swap_items(parent, smallest);
				parent = smallest;
			}
		}
	}
public:
	~HeapScheduler() { delete[] items_; }
	HeapScheduler() = default;
	HeapScheduler(const HeapScheduler&) = delete;
	HeapScheduler& operator=(const HeapScheduler&) = delete;
	void insert(const Packet& p) {
		if (size_ == MAX_PACKETS) throw std::runtime_error("Heap capacity reached");
		int child = size_++; items_[child] = p;
		while (child > 0) {
			int parent = (child - 1) / 2;
			if (!before(items_[child], items_[parent])) break;
			swap_items(child, parent); child = parent;
		}
	}
	int size() const { return size_; }
	std::uint64_t memory_bytes() const {
		return static_cast<std::uint64_t>(MAX_PACKETS) * sizeof(Packet);
	}
	bool find_id(std::uint32_t id) const { return find_index(id) >= 0; }
	bool cancel_id(std::uint32_t id) {
		const int index = find_index(id);
		if (index < 0) return false;
		remove_index(index);
		return true;
	}
	const Packet& peek_min() const {
		if (size_ == 0) throw std::runtime_error("Heap is empty");
		return items_[0];
	}
	Packet pop_min() {
		if (size_ == 0) throw std::runtime_error("Heap is empty");
		Packet result = items_[0]; items_[0] = items_[--size_];
		int parent = 0;
		while (true) {
			int left = 2 * parent + 1, right = left + 1, smallest = parent;
			if (left < size_ && before(items_[left], items_[smallest])) smallest = left;
			if (right < size_ && before(items_[right], items_[smallest])) smallest = right;
			if (smallest == parent) break;
			swap_items(parent, smallest); parent = smallest;
		}
		return result;
	}
};


// C++-only dataset generator: deterministic across runs because it uses a
// small explicitly defined PRNG rather than a language-specific distribution.
std::uint64_t random_next(std::uint64_t& state) {
	std::uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
	return z ^ (z >> 31);
}

std::uint64_t random_between(std::uint64_t& state, std::uint64_t low, std::uint64_t high) {
	return low + random_next(state) % (high - low + 1);
}

bool generate_csv(const std::string& path, int count) {
	std::ofstream file(path.c_str());
	if (!file) {
		std::cerr << "Could not create CSV file: " << path << '\n';
		return false;
	}
	file << "packet_id,arrival_time_ns,size_bytes,priority,flow_id,deadline_ns\n";
	std::uint64_t state = 2026;
	std::uint64_t arrival_ns = 0;
	for (int i = 1; i <= count; ++i) {
		if (i == 1 || random_between(state, 1, 100) <= 18)
			arrival_ns += random_between(state, 1000, 50000);
		else
			arrival_ns += random_between(state, 0, 200);

		const std::uint32_t size = static_cast<std::uint32_t>(random_between(state, 64, 1518));
		const std::uint64_t q = random_between(state, 0, 99);
		const int priority = q < 8 ? 0 : q < 22 ? 1 : q < 40 ? 2 : q < 58 ? 3 :
			q < 74 ? 4 : q < 86 ? 5 : q < 94 ? 6 : 7;
		const std::uint32_t flow = static_cast<std::uint32_t>(random_between(state, 1, 1000));
		const std::uint64_t budget = random_between(state, 2000000, 8000000) +
			static_cast<std::uint64_t>(priority) * 500000;
		file << i << ',' << arrival_ns << ',' << size << ',' << priority << ','
			<< flow << ',' << (arrival_ns + budget) << '\n';
	}
	return static_cast<bool>(file);
}

std::uint64_t duration_ns(std::uint32_t bytes) {
	const std::uint64_t bits_times_1000 = static_cast<std::uint64_t>(bytes) * 8000;
	return (bits_times_1000 + LINK_MBPS - 1) / LINK_MBPS;
}

struct Summary {
	int missed = 0;
	std::uint64_t digest = 14695981039346656037ULL;
	long double total_wait_ns = 0;
	std::uint64_t finish_ns = 0;
	double build_ms = 0;
	double dispatch_ms = 0;
	std::uint64_t owned_bytes = 0;
};

template <typename Scheduler>
Summary simulate(const Packet* packets, int count) {
	Scheduler scheduler;
	const auto build_start = std::chrono::steady_clock::now();
	for (int i = 0; i < count; ++i) scheduler.insert(packets[i]);
	const auto dispatch_start = std::chrono::steady_clock::now();
	Summary result;
	result.owned_bytes = scheduler.memory_bytes();
	std::uint64_t clock_ns = 0;
	for (int i = 0; i < count; ++i) {
		Packet p = scheduler.pop_min();
		const std::uint64_t start = std::max(clock_ns, p.arrival_ns);
		const std::uint64_t finish = start + duration_ns(p.size_bytes);
		const std::uint64_t wait = start - p.arrival_ns;
		if (finish > p.deadline_ns) ++result.missed;
		result.total_wait_ns += wait;
		clock_ns = finish;
		// FNV-1a over dispatched packet IDs; equal digest means same order here.
		for (int b = 0; b < 4; ++b) {
			result.digest ^= (p.id >> (8 * b)) & 0xffU;
			result.digest *= 1099511628211ULL;
		}
	}
	result.finish_ns = clock_ns;
	const auto dispatch_end = std::chrono::steady_clock::now();
	result.build_ms = std::chrono::duration<double, std::milli>(dispatch_start - build_start).count();
	result.dispatch_ms = std::chrono::duration<double, std::milli>(dispatch_end - dispatch_start).count();
	return result;
}

void print_summary(const char* name, const Summary& s, int count) {
	const double total_ms = s.build_ms + s.dispatch_ms;
	const double operations = static_cast<double>(count) * 2.0;
	const double ops_per_second = total_ms > 0 ? operations / (total_ms / 1000.0) : 0;
	std::cout << name << ": packets=" << count
		<< ", build_ms=" << s.build_ms
		<< ", dispatch_ms=" << s.dispatch_ms
		<< ", total_ms=" << total_ms
		<< ", owned_bytes=" << s.owned_bytes
		<< ", insert+dispatch_ops_per_sec=" << ops_per_second
		<< ", missed=" << s.missed
		<< ", average_wait_ns=" << static_cast<double>(s.total_wait_ns / count)
		<< ", makespan_ns=" << s.finish_ns
		<< ", order_digest=" << s.digest << '\n';
}

template <typename Scheduler>
std::uint32_t first_packet_id(const Packet* packets, int count) {
	Scheduler scheduler;
	for (int i = 0; i < count; ++i) scheduler.insert(packets[i]);
	return scheduler.peek_min().id;
}

bool run_peek_check(const std::string& path) {
	Packet* packets = new Packet[MAX_PACKETS];
	int count = 0;
	if (!load_csv(path, packets, count)) { delete[] packets; return false; }
	const std::uint32_t list_id = first_packet_id<ListScheduler>(packets, count);
	const std::uint32_t avl_id = first_packet_id<AvlScheduler>(packets, count);
	const std::uint32_t heap_id = first_packet_id<HeapScheduler>(packets, count);
	delete[] packets;
	std::cout << "Next packet without removal: list=" << list_id
		<< ", AVL=" << avl_id << ", heap=" << heap_id << '\n';
	if (list_id != avl_id || list_id != heap_id) {
		std::cerr << "FAIL: peek results differ.\n";
		return false;
	}
	std::cout << "PASS: peek returned the same next packet in all three structures.\n";
	return true;
}

template <typename Scheduler>
bool check_find_cancel(const Packet* packets, int count, std::uint32_t target,
	bool& was_found, bool& was_canceled,
	bool& found_after, bool& canceled_twice,
	std::uint32_t& next_id, int& size_before, int& size_after) {
	if (count < 2) return false;
	Scheduler scheduler;
	for (int i = 0; i < count; ++i) scheduler.insert(packets[i]);
	size_before = scheduler.size();
	was_found = scheduler.find_id(target);
	was_canceled = scheduler.cancel_id(target);
	found_after = scheduler.find_id(target);
	canceled_twice = scheduler.cancel_id(target);
	size_after = scheduler.size();
	if (scheduler.find_id(target) || !was_found || !was_canceled || found_after || canceled_twice ||
		size_after != size_before - 1)
		return false;
	next_id = scheduler.peek_min().id;
	return true;
}

bool run_find_cancel_check(const std::string& path, std::uint32_t target) {
	Packet* packets = new Packet[MAX_PACKETS];
	int count = 0;
	if (!load_csv(path, packets, count)) { delete[] packets; return false; }
	bool lf = false, lc = false, la = true, ld = true;
	bool af = false, ac = false, aa = true, ad = true;
	bool hf = false, hc = false, ha = true, hd = true;
	std::uint32_t ln = 0, an = 0, hn = 0;
	int lb = 0, lz = 0, ab = 0, az = 0, hb = 0, hz = 0;
	const bool lok = check_find_cancel<ListScheduler>(packets, count, target, lf, lc, la, ld, ln, lb, lz);
	const bool aok = check_find_cancel<AvlScheduler>(packets, count, target, af, ac, aa, ad, an, ab, az);
	const bool hok = check_find_cancel<HeapScheduler>(packets, count, target, hf, hc, ha, hd, hn, hb, hz);
	delete[] packets;
	std::cout << "ID " << target << " | list: found=" << (lf ? "yes" : "no")
		<< ", canceled=" << (lc ? "yes" : "no") << ", found_after=" << (la ? "yes" : "no")
		<< ", canceled_again=" << (ld ? "yes" : "no") << ", queue_size=" << lb << "->" << lz << ", next=" << ln << '\n';
	std::cout << "ID " << target << " | AVL: found=" << (af ? "yes" : "no")
		<< ", canceled=" << (ac ? "yes" : "no") << ", found_after=" << (aa ? "yes" : "no")
		<< ", canceled_again=" << (ad ? "yes" : "no") << ", queue_size=" << ab << "->" << az << ", next=" << an << '\n';
	std::cout << "ID " << target << " | heap: found=" << (hf ? "yes" : "no")
		<< ", canceled=" << (hc ? "yes" : "no") << ", found_after=" << (ha ? "yes" : "no")
		<< ", canceled_again=" << (hd ? "yes" : "no") << ", queue_size=" << hb << "->" << hz << ", next=" << hn << '\n';
	if (!lok || !aok || !hok || ln != an || ln != hn) {
		std::cerr << "FAIL: find/cancel results differ or target ID is absent.\n";
		return false;
	}
	std::cout << "PASS: find/cancel worked consistently; canceled packet is no longer queued.\n";
	return true;
}

// Reproducible 10,000-operation mixed stress workload. Each operation class
// occurs exactly 2,000 times, then the operation list is shuffled once.
constexpr int MIXED_OPERATION_COUNT = 10000;
constexpr int MIXED_REPEATS = 5;
enum MixedKind { MIX_INSERT, MIX_POP, MIX_PEEK, MIX_FIND, MIX_CANCEL };
struct MixedOperation {
	MixedKind kind;
	Packet packet;
	std::uint32_t id;
};
struct MixedResult {
	double setup_ms = 0;
	double mixed_ms = 0;
	std::uint64_t digest = 14695981039346656037ULL;
	int find_hits = 0;
	int cancel_hits = 0;
	int final_size = 0;
	std::uint64_t owned_bytes = 0;
};

void digest_value(std::uint64_t& digest, std::uint64_t value) {
	for (int b = 0; b < 8; ++b) {
		digest ^= (value >> (8 * b)) & 0xffU;
		digest *= 1099511628211ULL;
	}
}

void make_mixed_operations(const Packet* packets, int packet_count, MixedOperation* ops) {
	std::uint64_t state = 0x51A7E2026ULL;
	std::uint64_t latest_arrival = 0;
	for (int i = 0; i < packet_count; ++i)
		if (packets[i].arrival_ns > latest_arrival) latest_arrival = packets[i].arrival_ns;
	int insert_index = 0;
	for (int i = 0; i < MIXED_OPERATION_COUNT; ++i) {
		const MixedKind kind = static_cast<MixedKind>(i % 5);
		ops[i].kind = kind;
		ops[i].id = packets[random_between(state, 0, packet_count - 1)].id;
		ops[i].packet = Packet{};
		if (kind == MIX_INSERT) {
			const std::uint64_t arrival = latest_arrival +
				static_cast<std::uint64_t>(++insert_index) * 100;
			const int priority = static_cast<int>(random_between(state, 0, 7));
			const std::uint64_t extra = random_between(state, 3000000, 12000000);
			ops[i].packet = {
				static_cast<std::uint32_t>(1000001 + insert_index), arrival,
				static_cast<std::uint32_t>(random_between(state, 64, 1518)), priority,
				static_cast<std::uint32_t>(random_between(state, 1, 1000)),
				arrival + extra + static_cast<std::uint64_t>(priority) * 250000
			};
		}
	}
	for (int i = MIXED_OPERATION_COUNT - 1; i > 0; --i) {
		const int j = static_cast<int>(random_between(state, 0, static_cast<std::uint64_t>(i)));
		MixedOperation temp = ops[i]; ops[i] = ops[j]; ops[j] = temp;
	}
}

template <typename Scheduler>
MixedResult run_mixed_once(const Packet* packets, int packet_count, const MixedOperation* ops) {
	Scheduler scheduler;
	const auto setup_start = std::chrono::steady_clock::now();
	for (int i = 0; i < packet_count; ++i) scheduler.insert(packets[i]);
	const auto mixed_start = std::chrono::steady_clock::now();
	MixedResult result;
	result.owned_bytes = scheduler.memory_bytes();
	for (int i = 0; i < MIXED_OPERATION_COUNT; ++i) {
		const MixedOperation& op = ops[i];
		digest_value(result.digest, static_cast<std::uint64_t>(op.kind));
		switch (op.kind) {
		case MIX_INSERT:
			scheduler.insert(op.packet);
			digest_value(result.digest, op.packet.id);
			break;
		case MIX_POP: {
			const Packet p = scheduler.pop_min();
			digest_value(result.digest, p.id);
			break;
		}
		case MIX_PEEK: {
			const Packet& p = scheduler.peek_min();
			digest_value(result.digest, p.id);
			break;
		}
		case MIX_FIND: {
			const bool found = scheduler.find_id(op.id);
			result.find_hits += found ? 1 : 0;
			digest_value(result.digest, op.id);
			digest_value(result.digest, found ? 1 : 0);
			break;
		}
		case MIX_CANCEL: {
			const bool canceled = scheduler.cancel_id(op.id);
			result.cancel_hits += canceled ? 1 : 0;
			digest_value(result.digest, op.id);
			digest_value(result.digest, canceled ? 1 : 0);
			break;
		}
		}
	}
	const auto mixed_end = std::chrono::steady_clock::now();
	result.setup_ms = std::chrono::duration<double, std::milli>(mixed_start - setup_start).count();
	result.mixed_ms = std::chrono::duration<double, std::milli>(mixed_end - mixed_start).count();
	result.final_size = scheduler.size();
	return result;
}

bool same_mixed_result(const MixedResult& a, const MixedResult& b) {
	return a.digest == b.digest && a.find_hits == b.find_hits &&
		a.cancel_hits == b.cancel_hits && a.final_size == b.final_size;
}

void write_mixed_row(std::ofstream& out, int n, int repeat, const char* name,
	const MixedResult& r) {
	out << n << ',' << repeat << ',' << MIXED_OPERATION_COUNT << ',' << name << ','
		<< r.setup_ms << ',' << r.mixed_ms << ','
		<< (MIXED_OPERATION_COUNT / (r.mixed_ms / 1000.0)) << ','
		<< 2000 << ',' << 2000 << ',' << 2000 << ',' << 2000 << ',' << 2000 << ','
		<< r.find_hits << ',' << r.cancel_hits << ',' << r.final_size << ','
		<< r.owned_bytes << ',' << r.digest << '\n';
}

bool run_mixed_benchmark() {
	const std::string path = "packets_10000.csv";
	Packet* packets = new Packet[MAX_PACKETS];
	int count = 0;
	if (!load_csv(path, packets, count)) { delete[] packets; return false; }
	if (count > MAX_PACKETS - 2000) {
		std::cerr << "Mixed test needs room for 2,000 inserted packets; use a base CSV <= 98,000 rows.\n";
		delete[] packets;
		return false;
	}
	MixedOperation* ops = new MixedOperation[MIXED_OPERATION_COUNT];
	make_mixed_operations(packets, count, ops);
	std::ofstream output("mixed_benchmark_results_memory.csv");
	if (!output) {
		std::cerr << "Could not create mixed_benchmark_results_memory.csv.\n";
		delete[] ops; delete[] packets; return false;
	}
	output << "base_records,repeat,mixed_ops,structure,setup_ms,mixed_ms,ops_per_sec,"
		"insert_ops,pop_ops,peek_ops,find_ops,cancel_ops,find_hits,cancel_hits,final_size,setup_owned_bytes,result_digest\n";

	for (int repeat = 1; repeat <= MIXED_REPEATS; ++repeat) {
		MixedResult list, avl, heap;
		if (repeat % 3 == 1) {
			list = run_mixed_once<ListScheduler>(packets, count, ops);
			avl = run_mixed_once<AvlScheduler>(packets, count, ops);
			heap = run_mixed_once<HeapScheduler>(packets, count, ops);
		}
		else if (repeat % 3 == 2) {
			avl = run_mixed_once<AvlScheduler>(packets, count, ops);
			heap = run_mixed_once<HeapScheduler>(packets, count, ops);
			list = run_mixed_once<ListScheduler>(packets, count, ops);
		}
		else {
			heap = run_mixed_once<HeapScheduler>(packets, count, ops);
			list = run_mixed_once<ListScheduler>(packets, count, ops);
			avl = run_mixed_once<AvlScheduler>(packets, count, ops);
		}
		if (!same_mixed_result(list, avl) || !same_mixed_result(list, heap)) {
			std::cerr << "Mixed-operation results differ at repeat " << repeat << ".\n";
			delete[] ops; delete[] packets; return false;
		}
		write_mixed_row(output, count, repeat, "list", list);
		write_mixed_row(output, count, repeat, "avl", avl);
		write_mixed_row(output, count, repeat, "heap", heap);
		std::cout << "Mixed repeat " << repeat << "/" << MIXED_REPEATS
			<< " | 10,000 ops (list, AVL, heap) ms: "
			<< list.mixed_ms << ", " << avl.mixed_ms << ", " << heap.mixed_ms
			<< " | find hits=" << list.find_hits
			<< ", cancel hits=" << list.cancel_hits << " | PASS\n";
	}
	output.close();
	delete[] ops; delete[] packets;
	std::cout << "Saved 15 rows to mixed_benchmark_results_memory.csv.\n";
	return true;
}

bool same_result(const Summary& a, const Summary& b) {
	return a.digest == b.digest && a.missed == b.missed && a.finish_ns == b.finish_ns &&
		a.total_wait_ns == b.total_wait_ns;
}

void write_benchmark_row(std::ofstream& output, int n, int repeat,
	const char* name, const Summary& s) {
	const double total_ms = s.build_ms + s.dispatch_ms;
	const double ops_per_second = total_ms > 0
		? (2.0 * n) / (total_ms / 1000.0) : 0;
	output << n << ',' << repeat << ',' << name << ','
		<< s.build_ms << ',' << s.dispatch_ms << ',' << total_ms << ','
		<< s.owned_bytes << ',' << ops_per_second << ',' << s.missed << ','
		<< static_cast<double>(s.total_wait_ns / n) << ','
		<< s.finish_ns << ',' << s.digest << '\n';
}

bool run_benchmark_sweep() {
	const int sizes[] = { 10000, 25000, 50000, 100000 };
	const int repeats = 5;
	std::ofstream output("benchmark_results_memory.csv");
	if (!output) {
		std::cerr << "Could not create benchmark_results_memory.csv.\n";
		return false;
	}
	output << "records,repeat,structure,build_ms,dispatch_ms,total_ms,owned_bytes,ops_per_sec,"
		"deadline_misses,average_wait_ns,makespan_ns,order_digest\n";

	Packet* packets = new Packet[MAX_PACKETS];
	for (std::size_t si = 0; si < sizeof(sizes) / sizeof(sizes[0]); ++si) {
		const int expected_count = sizes[si];
		const std::string path = "packets_" + std::to_string(expected_count) + ".csv";
		int count = 0;
		std::cout << "Loading " << path << "...\n";
		if (!load_csv(path, packets, count) || count != expected_count) {
			std::cerr << "Expected " << expected_count << " rows in " << path
				<< ", but loaded " << count << ".\n";
			delete[] packets;
			return false;
		}

		for (int repeat = 1; repeat <= repeats; ++repeat) {
			Summary list, avl, heap;
			// Rotate run order to reduce a consistent first/last-run bias.
			if (repeat % 3 == 1) {
				list = simulate<ListScheduler>(packets, count);
				avl = simulate<AvlScheduler>(packets, count);
				heap = simulate<HeapScheduler>(packets, count);
			}
			else if (repeat % 3 == 2) {
				avl = simulate<AvlScheduler>(packets, count);
				heap = simulate<HeapScheduler>(packets, count);
				list = simulate<ListScheduler>(packets, count);
			}
			else {
				heap = simulate<HeapScheduler>(packets, count);
				list = simulate<ListScheduler>(packets, count);
				avl = simulate<AvlScheduler>(packets, count);
			}
			if (!same_result(list, avl) || !same_result(list, heap)) {
				std::cerr << "Scheduler mismatch at N=" << count
					<< ", repeat " << repeat << ".\n";
				delete[] packets;
				return false;
			}
			write_benchmark_row(output, count, repeat, "list", list);
			write_benchmark_row(output, count, repeat, "avl", avl);
			write_benchmark_row(output, count, repeat, "heap", heap);
			std::cout << "N=" << count << " repeat=" << repeat
				<< " | total ms (list, AVL, heap): "
				<< list.build_ms + list.dispatch_ms << ", "
				<< avl.build_ms + avl.dispatch_ms << ", "
				<< heap.build_ms + heap.dispatch_ms << " | PASS\n";
		}
	}
	delete[] packets;
	output.close();
	std::cout << "Saved 60 benchmark rows to benchmark_results_memory.csv.\n";
	return true;
}

int main() {
	std::cout << "Choose: 1 = generate dataset, 2 = run one CSV, 3 = benchmark all sizes, 4 = peek, 5 = find/cancel ID, 6 = 10k mixed benchmark: ";
	int mode = 0;
	if (!(std::cin >> mode) || (mode != 1 && mode != 2 && mode != 3 && mode != 4 && mode != 5 && mode != 6)) {
		std::cerr << "Choose 1, 2, 3, 4, 5, or 6.\n";
		return 1;
	}
	if (mode == 3) return run_benchmark_sweep() ? 0 : 1;
	if (mode == 6) return run_mixed_benchmark() ? 0 : 1;
	std::string path;
	if (mode == 4) {
		std::cout << "CSV file path: ";
		std::getline(std::cin >> std::ws, path);
		return run_peek_check(path) ? 0 : 1;
	}
	if (mode == 5) {
		std::uint32_t target = 0;
		std::cout << "CSV file path: ";
		std::getline(std::cin >> std::ws, path);
		std::cout << "Packet ID to find and cancel: ";
		if (!(std::cin >> target)) { std::cerr << "Invalid packet ID.\n"; return 1; }
		return run_find_cancel_check(path, target) ? 0 : 1;
	}
	if (mode == 1) {
		int requested_count = 0;
		std::cout << "Choose dataset size (10000, 25000, 50000, or 100000): ";
		if (!(std::cin >> requested_count) ||
			(requested_count != 10000 && requested_count != 25000 &&
				requested_count != 50000 && requested_count != 100000)) {
			std::cerr << "Enter one of: 10000, 25000, 50000, 100000.\n";
			return 1;
		}
		std::cout << "Output CSV filename (example: packets_" << requested_count << ".csv): ";
		std::getline(std::cin >> std::ws, path);
		if (!generate_csv(path, requested_count)) return 1;
		std::cout << "Generated " << requested_count << " packet records in " << path << ".\n";
		return 0;
	}

	Packet* packets = new Packet[MAX_PACKETS]; // heap allocation avoids Windows stack limits
	int count = 0;
	std::cout << "CSV file path: ";
	std::getline(std::cin >> std::ws, path); // paths containing spaces are accepted
	if (!load_csv(path, packets, count)) { delete[] packets; return 1; }
	std::cout << "Loaded " << count << " packet records. Running all three schedulers...\n";

	const Summary list = simulate<ListScheduler>(packets, count);
	const Summary avl = simulate<AvlScheduler>(packets, count);
	const Summary heap = simulate<HeapScheduler>(packets, count);
	print_summary("Linked list", list, count);
	print_summary("AVL tree", avl, count);
	print_summary("Binary min-heap", heap, count);
	delete[] packets;

	if (list.digest != avl.digest || list.digest != heap.digest ||
		list.missed != avl.missed || list.missed != heap.missed ||
		list.finish_ns != avl.finish_ns || list.finish_ns != heap.finish_ns) {
		std::cerr << "FAIL: scheduler outputs differ.\n";
		return 1;
	}
	std::cout << "PASS: all three structures produced the same schedule and simulation totals.\n";
	return 0;
}
