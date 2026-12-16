using CGUtilities;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    public class MonotonePartitioning : Algorithm
    {
        private enum VertexType { Start, End, Split, Merge, Regular }

        private List<Point> vertices;
        private VertexType[] types;
        private int[] helper;
        private SortedSet<int> status;
        private double sweepY;
        private double probeX;
        private int n;

        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons, ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (outLines == null) outLines = new List<Line>();
            if (polygons == null || polygons.Count == 0) return;

            foreach (Polygon polygon in polygons)
            {
                if (polygon == null || polygon.lines == null || polygon.lines.Count < 3)
                    continue;

                vertices = polygon.lines.Select(l => l.Start).ToList();
                n = vertices.Count;

                double signedArea2 = 0;
                for (int i = 0; i < n; i++)
                    signedArea2 += HelperMethods.CrossProduct(vertices[i], vertices[(i + 1) % n]);

                if (signedArea2 < 0)
                    vertices.Reverse();

                types = new VertexType[n];
                for (int i = 0; i < n; i++)
                    types[i] = GetVertexType(i);

                List<int> queue = Enumerable.Range(0, n).ToList();
                queue.Sort((a, b) =>
                {
                    if (Math.Abs(vertices[a].Y - vertices[b].Y) > Constants.Epsilon)
                        return vertices[b].Y.CompareTo(vertices[a].Y);
                    int xCmp = vertices[a].X.CompareTo(vertices[b].X);
                    return xCmp != 0 ? xCmp : a.CompareTo(b);
                });

                helper = new int[n];
                for (int i = 0; i < n; i++)
                    helper[i] = -1;

                status = new SortedSet<int>(Comparer<int>.Create((a, b) =>
                {
                    if (a == b) return 0;
                    if (a == int.MinValue) return -1;
                    if (b == int.MinValue) return 1;
                    double xa = (a == -1) ? probeX : GetEdgeX(a, sweepY);
                    double xb = (b == -1) ? probeX : GetEdgeX(b, sweepY);
                    if (Math.Abs(xa - xb) > Constants.Epsilon)
                        return xa.CompareTo(xb);
                    return a.CompareTo(b);
                }));

                foreach (int v in queue)
                {
                    sweepY = vertices[v].Y;
                    if (types[v] == VertexType.Start)
                    {
                        status.Add(v);
                        helper[v] = v;
                    }
                    else if (types[v] == VertexType.End)
                    {
                        int prevEdge = (v - 1 + n) % n;
                        AddDiagonal(prevEdge, v, outLines);
                        status.Remove(prevEdge);
                    }
                    else if (types[v] == VertexType.Split)
                    {
                        int leftEdge = FindLeftEdge(v);
                        if (leftEdge != -1 && helper[leftEdge] != -1)
                        {
                            outLines.Add(new Line(vertices[v], vertices[helper[leftEdge]]));
                            helper[leftEdge] = v;
                        }
                        status.Add(v);
                        helper[v] = v;
                    }
                    else if (types[v] == VertexType.Merge)
                    {
                        int prevEdge = (v - 1 + n) % n;
                        AddDiagonal(prevEdge, v, outLines);
                        status.Remove(prevEdge);

                        int leftEdge = FindLeftEdge(v);
                        if (leftEdge != -1)
                        {
                            AddDiagonal(leftEdge, v, outLines);
                            helper[leftEdge] = v;
                        }
                    }
                    else if (types[v] == VertexType.Regular)
                    {
                        int prevEdge = (v - 1 + n) % n;
                        if (IsAbove(vertices[prevEdge], vertices[v]))
                        {
                            AddDiagonal(prevEdge, v, outLines);
                            status.Remove(prevEdge);
                            status.Add(v);
                            helper[v] = v;
                        }
                        else
                        {
                            int leftEdge = FindLeftEdge(v);
                            if (leftEdge != -1)
                            {
                                AddDiagonal(leftEdge, v, outLines);
                                helper[leftEdge] = v;
                            }
                        }
                    }
                }
            }
        }

        private VertexType GetVertexType(int i)
        {
            Point prev = vertices[(i - 1 + n) % n];
            Point curr = vertices[i];
            Point next = vertices[(i + 1) % n];

            bool belowPrev = IsAbove(curr, prev);
            bool belowNext = IsAbove(curr, next);
            Enums.TurnType turn = HelperMethods.CheckTurn(new Line(prev, curr), next);

            if (belowPrev && belowNext)
                return (turn == Enums.TurnType.Left) ? VertexType.Start : VertexType.Split;

            if (!belowPrev && !belowNext)
                return (turn == Enums.TurnType.Left) ? VertexType.End : VertexType.Merge;

            return VertexType.Regular;
        }

        private void AddDiagonal(int edgeIndex, int v, List<Line> outLines)
        {
            int h = helper[edgeIndex];
            if (h != -1 && types[h] == VertexType.Merge)
                outLines.Add(new Line(vertices[v], vertices[h]));
        }

        private int FindLeftEdge(int v)
        {
            if (status.Count == 0) return -1;
            probeX = vertices[v].X;
            if (GetEdgeX(status.Min, sweepY) >= probeX - Constants.Epsilon)
                return -1;
            return status.GetViewBetween(int.MinValue, -1).Max;
        }

        private double GetEdgeX(int edgeIndex, double y)
        {
            Point start = vertices[edgeIndex];
            Point end = vertices[(edgeIndex + 1) % n];

            if (Math.Abs(end.Y - start.Y) <= Constants.Epsilon)
                return start.X;

            return start.X + (end.X - start.X) * (y - start.Y) / (end.Y - start.Y);
        }

        private bool IsAbove(Point a, Point b)
        {
            if (Math.Abs(a.Y - b.Y) > Constants.Epsilon)
                return a.Y > b.Y;
            return a.X < b.X;
        }

        public override string ToString()
        {
            return "Monotone Partitioning";
        }
    }
}
