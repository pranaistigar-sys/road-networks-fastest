# Fastest multi-source Dijkstra for up to 32 directed road networks.
# Reads the single /input/<id>.in file, writes /output/<id>.out:
# one "reachable_count distance_sum" line per map.
# Heap entries are packed into single ints to avoid tuple allocation
# and comparison: (dist << 13) | node (N <= 5000 < 8192). Adjacency is
# two parallel lists per node (targets, weights) built from stride
# slices of the flat int array -- measured faster than packed edges,
# tuples, CSR, or parallel-edge dedup on dense/chain/grid/random maps.
# _heapq is the C module; importing heapq.py would cost its compile
# time on every run.
from _heapq import heappush, heappop, heapify
from os import environ, listdir


def main():
    push = heappush
    pop = heappop
    in_dir = environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = listdir(in_dir)[0]
    with open(in_dir + "/" + name, "rb") as f:
        a = list(map(int, f.read().split()))
    i = 1
    out = []
    for _ in range(a[0]):
        n, m, s = a[i], a[i + 1], a[i + 2]
        i += 3
        hubs = a[i:i + s]
        i += s
        adjv = [[] for _ in range(n)]
        adjw = [[] for _ in range(n)]
        end = i + 3 * m
        for u, v, w in zip(a[i:end:3], a[i + 1:end:3], a[i + 2:end:3]):
            adjv[u].append(v)
            adjw[u].append(w)
        i = end
        dist = [1 << 62] * n
        for h in hubs:
            dist[h] = 0
        heap = list(hubs)
        heapify(heap)
        cnt = 0
        tot = 0
        while heap:
            x = pop(heap)
            d = x >> 13
            u = x & 8191
            if d != dist[u]:
                continue
            cnt += 1
            tot += d
            if cnt == n:
                break
            for v, w in zip(adjv[u], adjw[u]):
                nd = d + w
                if nd < dist[v]:
                    dist[v] = nd
                    push(heap, (nd << 13) | v)
        out.append(f"{cnt} {tot}")
    with open(out_dir + "/" + name[:-3] + ".out", "w") as f:
        f.write("\n".join(out) + "\n")


main()
