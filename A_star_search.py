import heapq

# 1. Complete graph (adjacency list for all cities)
graph = {
    "Disaneng": ["Mahikeng", "Madibogo"],
    "Mahikeng": ["Disaneng", "Mmabatho", "Slurry", "Bakerville", "Madibogo"],
    "Mmabatho": ["Mahikeng", "Slurry"],
    "Slurry": ["Mahikeng", "Mmabatho", "Zeerust", "Groot Marico", "Bakerville"],
    "Zeerust": ["Slurry", "Groot Marico"],
    "Groot Marico": ["Slurry", "Zeerust", "Bakerville"],
    "Bakerville": ["Mahikeng", "Slurry", "Groot Marico", "Lichtenburg"],
    "Lichtenburg": ["Bakerville", "Coligny"],
    "Coligny": ["Lichtenburg", "Ottosdal"],
    "Ottosdal": ["Coligny", "Sannieshof"],
    "Sannieshof": ["Ottosdal", "Delareyville", "Madibogo"],
    "Delareyville": ["Sannieshof"],
    "Madibogo": ["Disaneng", "Mahikeng", "Sannieshof"]
}

# 2. Complete distance weights (km) – undirected
weights = {
    ("Disaneng", "Mahikeng"): 45,      # corrected from 25 (given table had 45)
    ("Disaneng", "Madibogo"): 60,
    ("Mahikeng", "Mmabatho"): 15,
    ("Mahikeng", "Slurry"): 30,
    ("Mahikeng", "Bakerville"): 35,
    ("Mahikeng", "Madibogo"): 30,
    ("Mmabatho", "Slurry"): 30,
    ("Slurry", "Zeerust"): 25,
    ("Slurry", "Groot Marico"): 40,
    ("Slurry", "Bakerville"): 25,
    ("Zeerust", "Groot Marico"): 20,
    ("Groot Marico", "Bakerville"): 25,
    ("Bakerville", "Lichtenburg"): 30,
    ("Lichtenburg", "Coligny"): 25,
    ("Coligny", "Ottosdal"): 35,
    ("Ottosdal", "Sannieshof"): 20,
    ("Sannieshof", "Delareyville"): 25,
    ("Sannieshof", "Madibogo"): 35
}

# 3. Heuristic (traffic per city) – straight‑line estimate to goal (Coligny)
heuristic = {
    "Disaneng": 70,
    "Mahikeng": 50,
    "Mmabatho": 55,
    "Slurry": 45,
    "Zeerust": 65,
    "Groot Marico": 75,
    "Bakerville": 30,
    "Lichtenburg": 20,
    "Coligny": 0,
    "Ottosdal": 25,
    "Sannieshof": 40,
    "Delareyville": 55,
    "Madibogo": 60
}

# 4. Undirected edge cost
def get_cost(a, b, weights):
    if (a, b) in weights:
        return weights[(a, b)]
    elif (b, a) in weights:
        return weights[(b, a)]
    else:
        raise ValueError(f"No weight found between '{a}' and '{b}'")

# 5. A* Search algorithm (corrected)
def astar(graph, weights, heuristic, start, goal):
    open_set = []
    heapq.heappush(open_set, (heuristic[start], start))

    came_from = {}
    g_score = {node: float("inf") for node in graph}
    g_score[start] = 0

    f_score = {node: float("inf") for node in graph}
    f_score[start] = heuristic[start]

    visited_order = []

    while open_set:
        _, current = heapq.heappop(open_set)

        if current not in visited_order:
            visited_order.append(current)

        if current == goal:
            # Reconstruct path
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, visited_order, g_score[goal]

        for neighbor in graph[current]:
            cost = get_cost(current, neighbor, weights)
            tentative_g = g_score[current] + cost

            if tentative_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score[neighbor] = tentative_g + heuristic[neighbor]
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    return None, visited_order, float("inf")

# 6. Run the search
start = "Disaneng"
goal = "Coligny"

path, visited_order, total_cost = astar(graph, weights, heuristic, start, goal)

# 7. Display results
print("=" * 60)
print("TRUCK LOGISTICS ROUTE OPTIMIZATION (A* SEARCH)")
print("=" * 60)
print(f"\nStart: {start}")
print(f"Goal: {goal}\n")

if path:
    print("Optimal route found:")
    print(" -> ".join(path))
    print(f"\nTotal travel cost: {total_cost} km")
    print(f"Number of cities visited: {len(path)}")
    print(f"Nodes explored (in order): {visited_order}")
else:
    print("No route found!")

print("\n" + "=" * 60)