
% Nodes
type(normal).
type(working_only).
type(open_weather).
type(closed).
type(restricted).

% Roads: road(Node1, Node2, Type, Distance, Cost).
road(a, b, normal, 5, 5).
road(b, c, restricted, 4, 0).
road(c, d, restricted, 4, 0).
road(d, e, normal, 6, 6).
road(e, y, working_only, 3, 4).
road(f, g, closed, 2, 0).
road(g, h, normal, 5, 5).
road(h, i, open_weather, 6, 6).
road(i, z, open_weather, 7, 7).
road(j, k, working_only, 3, 4).
road(k, l, normal, 4, 4).
road(l, m, normal, 4, 4).
road(m, n, normal, 5, 5).
road(n, o, working_only, 3, 4).
road(o, p, closed, 2, 0).
road(p, q, closed, 2, 0).
road(q, r, working_only, 3, 4).
road(r, s, open_weather, 6, 6).
road(s, x, open_weather, 7, 7).
road(t, u, restricted, 4, 0).
road(u, v, restricted, 4, 0).
road(v, w, restricted, 4, 0).

% Bidirectional connection
connected(X, Y, T, D, C) :- road(X, Y, T, D, C).
connected(X, Y, T, D, C) :- road(Y, X, T, D, C).

% Valid road for visitors
valid_type(normal).
valid_type(working_only).
valid_type(open_weather).

valid_road(X, Y) :- connected(X, Y, T, _, _), valid_type(T).

% Path cost and distance
path_cost([_], 0, 0).
path_cost([A,B|Rest], Distance, Cost) :-
    connected(A, B, _, D, C),
    path_cost([B|Rest], D1, C1),
    Distance is D + D1,
    Cost is C + C1.

% BFS
bfs(Start, Goal, Path, Distance, Cost) :- bfs_helper([[Start]], Goal, RevPath), reverse(RevPath, Path), path_cost(Path, Distance, Cost).

bfs_helper([[Goal|Rest]|_], Goal, [Goal|Rest]).
bfs_helper([CurrentPath|OtherPaths], Goal, Path) :-
    CurrentPath = [CurrentNode|_],
    findall([NextNode|CurrentPath],
        (valid_road(CurrentNode, NextNode), \+ member(NextNode, CurrentPath)),
        NewPaths),
    append(OtherPaths, NewPaths, UpdatedPaths),
    bfs_helper(UpdatedPaths, Goal, Path).

% DFS
dfs(Start, Goal, Path, Distance, Cost) :- dfs_helper(Start, Goal, [Start], Path), path_cost(Path, Distance, Cost).

dfs_helper(Goal, Goal, Path, Path).
dfs_helper(Current, Goal, Visited, Path) :-
    valid_road(Current, Next),
    \+ member(Next, Visited),
    dfs_helper(Next, Goal, [Next|Visited], Path).

% All paths
all_paths(Start, Goal, Paths) :- findall(Path, dfs_helper(Start, Goal, [Start], Path), Paths).

% A* (using distance as heuristic)
a_star(Start, Goal, Path, Distance, Cost) :-
    a_star_helper([[Start]], Goal, Path),
    path_cost(Path, Distance, Cost).

a_star_helper([[Goal|Rest]|_], Goal, Path) :- reverse([Goal|Rest], Path).
a_star_helper(Paths, Goal, Path) :-
    select_best(Paths, BestPath),
    BestPath = [CurrentNode|_],
    findall([NextNode|BestPath],
        (valid_road(CurrentNode, NextNode), \+ member(NextNode, BestPath)),
        NewPaths),
    append(Paths, NewPaths, UpdatedPaths),
    delete(UpdatedPaths, BestPath, RemainingPaths),
    a_star_helper(RemainingPaths, Goal, Path).

select_best(Paths, BestPath) :-
    map_list_to_pairs(path_length, Paths, Pairs),
    keysort(Pairs, [ _-BestPath | _ ]).

path_length(Path, Length) :- path_cost(Path, Length, _).
