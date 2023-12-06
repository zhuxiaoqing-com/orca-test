using Unity.Burst;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

public struct ObstacleTreeNode
{
    public int obstacleIndex;
    public int left;
    public int right;
}

public struct ObstacleCollection : IComponentData
{
    public NativeList<Obstacle> obstacles;
    public NativeList<ObstacleTreeNode> obstacleTree;
    public bool updateObstacleKDTree;
}

public partial struct ObstacleSystem : ISystem
{
    [BurstCompile]
    public void OnCreate(ref SystemState state)
    {
        state.EntityManager.AddComponentData(state.SystemHandle, new ObstacleCollection()
        {
            obstacles = new NativeList<Obstacle>(Allocator.Persistent),
            obstacleTree = new NativeList<ObstacleTreeNode>(),
            updateObstacleKDTree = false
        });
    }

    [BurstCompile]
    public void OnUpdate(ref SystemState state)
    {
        ObstacleCollection obstacleCollection = state.EntityManager.GetComponentData<ObstacleCollection>(state.SystemHandle);
        if (!obstacleCollection.updateObstacleKDTree)
        {
            return;
        }
        obstacleCollection.obstacles.Clear();
        obstacleCollection.updateObstacleKDTree = false;
        
        // 使用引用，简化代码
        ref NativeList<Obstacle> obstaclesList = ref obstacleCollection.obstacles;

        foreach (DynamicBuffer<ObstacleVertex> obstaclePolygon in SystemAPI.Query<DynamicBuffer<ObstacleVertex>>())
        {
            if (obstaclePolygon.Length < 2)
            {
                continue;
            }
            
            // 当前polygon在obstacleCollection.obstacles列表里的开始索引值
            int obstacleStateIndex = obstaclesList.Length;
            
            // 遍历多边形的每一个顶点，并生成Obstacle，加入obstaclesList列表
            for (int i = 0; i < obstaclePolygon.Length; ++i)
            {
                float2 currentPosition = obstaclePolygon[i].position;
                
                Obstacle obstacle = new Obstacle()
                {
                    point = currentPosition
                };

                if (i != 0)
                {
                    // obstaclesList.Length就是上一个Obstacle的索引
                    obstacle.prevIndex = obstaclesList.Length - 1;
                    // 更新上一个Obstacle的nextIndex
                    Obstacle prev = obstaclesList[obstacle.prevIndex];
                    prev.nextIndex = obstaclesList.Length;
                    obstaclesList[obstacle.prevIndex] = prev;
                }

                if (i == obstaclePolygon.Length - 1)
                {
                    // obstacleStateIndex就是obstaclePolygon[0]在obstaclesList列表里的索引
                    // 这个索引就是下一个Obstacle的索引
                    obstacle.nextIndex = obstacleStateIndex;
                    // 更新下一个Obstacle的prevIndex
                    Obstacle next = obstaclesList[obstacle.nextIndex];
                    next.prevIndex = obstaclesList.Length;
                    obstaclesList[obstacle.nextIndex] = next;
                }
                
                // 下一个顶点的position
                // 如果是polygon的最后一个顶点，那么下一个顶点就是第一个顶点；
                // 如果不是polygon的最后一个顶点，那么下一个顶点就是索引为i+1的顶点。
                float2 nextPosition = obstaclePolygon[i == obstaclePolygon.Length - 1 ? 0 : i + 1].position;
                // 使用下一个顶点的position更新obstacle的方向
                obstacle.direction = math.normalizesafe(nextPosition - currentPosition);

                if (obstaclePolygon.Length == 2)
                {
                    // 如果并不是多边形，而是一条线段：
                    // 线段也算凸多边形
                    obstacle.convex = true;
                }
                else
                {
                    // 上一个顶点的Position
                    // 如果是polygon的第一个顶点，那么上一个顶点就是最后一个顶点；
                    // 如果不是polygon的第一个顶点，那么上一个顶点就是索引为i-1的顶点。
                    float2 prevPosition = obstaclePolygon[i == 0 ? obstaclePolygon.Length - 1 : i - 1].position;
                    // 逆时针看，下一个顶点总是在【上一个顶点和当前顶点组成的线段】的左边，则说明是凸多边形
                    obstacle.convex = RVOMath.leftOf(prevPosition, currentPosition, nextPosition) >= 0.0f;
                }

                obstacle.id = obstaclesList.Length;
                obstaclesList.Add(obstacle);
            }
        }

        NativeList<int> obstaclesIndices = new NativeList<int>(obstaclesList.Length, Allocator.Temp);
        for (int i = 0; i < obstaclesList.Length; ++i)
        {
            obstaclesIndices.Add(i);
        }
        BuildObstacleTreeRecursive(ref obstaclesList, ref obstacleCollection.obstacleTree, in obstaclesIndices);
        obstaclesIndices.Dispose();
    }
    
    private int BuildObstacleTreeRecursive(ref NativeList<Obstacle> obstacles, ref NativeList<ObstacleTreeNode> obstacleTree, in NativeList<int> obstaclesIndices)
    {
        if (obstaclesIndices.Length == 0)
        {
            return -1;
        }

        ObstacleTreeNode node = new ObstacleTreeNode();

        int optimalSplit = 0;
        int minLeft = obstaclesIndices.Length;
        int minRight = obstaclesIndices.Length;

        for (int i = 0; i < obstaclesIndices.Length; ++i)
        {
            int leftSize = 0;
            int rightSize = 0;

            int indexI = obstaclesIndices[i];

            Obstacle obstacleI1 = obstacles[indexI];
            Obstacle obstacleI2 = obstacles[obstacleI1.nextIndex];

            for (int j = 0; j < obstaclesIndices.Length; ++j)
            {
                if (i == j)
                {
                    continue;
                }

                int indexJ = obstaclesIndices[j];

                Obstacle obstacleJ1 = obstacles[indexJ];
                Obstacle obstacleJ2 = obstacles[obstacleJ1.nextIndex];

                float j1LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                float j2LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);

                if (j1LeftOfI >= -math.EPSILON && j2LeftOfI >= -math.EPSILON)
                {
                    ++leftSize;
                }
                else if (j1LeftOfI <= math.EPSILON && j2LeftOfI <= math.EPSILON)
                {
                    ++rightSize;
                }
                else
                {
                    ++leftSize;
                    ++rightSize;
                }

                if (new FloatPair(math.max(leftSize, rightSize), math.min(leftSize, rightSize))
                    >=
                    new FloatPair(math.max(minLeft, minRight), math.min(minLeft, minRight)))
                {
                    break;
                }
            }

            if (new FloatPair(math.max(leftSize, rightSize), math.min(leftSize, rightSize))
                <
                new FloatPair(math.max(minLeft, minRight), math.min(minLeft, minRight)))
            {
                minLeft = leftSize;
                minRight = rightSize;
                optimalSplit = i;
            }
        }

        {
            NativeList<int> leftObstacles = new NativeList<int>(Allocator.Temp);
            for (int n = 0; n < minLeft; ++n)
            {
                leftObstacles.Add(-1);
            }
            NativeList<int> rightObstacles = new NativeList<int>(Allocator.Temp);
            for (int n = 0; n < minRight; ++n)
            {
                rightObstacles.Add(-1);
            }

            int leftCounter = 0;
            int rightCounter = 0;
            int i = optimalSplit;

            int indexI = obstaclesIndices[i];

            Obstacle obstacleI1 = obstacles[indexI];
            Obstacle obstacleI2 = obstacles[obstacleI1.nextIndex];

            for (int j = 0; j < obstaclesIndices.Length; ++j)
            {
                if (i == j)
                {
                    continue;
                }

                int indexJ = obstaclesIndices[j];

                Obstacle obstacleJ1 = obstacles[indexJ];
                Obstacle obstacleJ2 = obstacles[obstacleJ1.nextIndex];

                float j1LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                float j2LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);
                
                if (j1LeftOfI >= -math.EPSILON && j2LeftOfI >= -math.EPSILON)
                {
                    leftObstacles[leftCounter++] = indexJ;
                }
                else if (j1LeftOfI <= math.EPSILON && j2LeftOfI <= math.EPSILON)
                {
                    leftObstacles[rightCounter++] = indexJ;
                }
                else
                {
                    float t = RVOMath.det(obstacleI2.point - obstacleI1.point, obstacleJ1.point - obstacleI1.point) /
                              RVOMath.det(obstacleI2.point - obstacleI1.point, obstacleJ1.point - obstacleJ2.point);

                    float2 splitPoint = obstacleJ1.point + t * (obstacleJ2.point - obstacleJ1.point);

                    int nextIndexJ = obstacleJ1.nextIndex;
                    int indexNew = obstacles.Length;
                    Obstacle newObstacle = new Obstacle()
                    {
                        point = splitPoint,
                        prevIndex = indexJ,
                        nextIndex = nextIndexJ,
                        convex = true,
                        direction = obstacleJ1.direction,
                        id = indexNew
                    };
                    obstacles.Add(newObstacle);

                    obstacleJ1.nextIndex = indexNew;
                    obstacles[indexJ] = obstacleJ1;

                    obstacleJ2.prevIndex = indexNew;
                    obstacles[nextIndexJ] = obstacleJ2;

                    if (j1LeftOfI > 0.0f)
                    {
                        leftObstacles[leftCounter++] = indexJ;
                        rightObstacles[rightCounter++] = indexNew;
                    }
                    else
                    {
                        rightObstacles[rightCounter++] = indexJ;
                        leftObstacles[leftCounter++] = indexNew;
                    }
                }
            }
            
            node.obstacleIndex = indexI;
            node.left = BuildObstacleTreeRecursive(ref obstacles, ref obstacleTree, in leftObstacles);
            node.right = BuildObstacleTreeRecursive(ref obstacles, ref obstacleTree, in rightObstacles);

            leftObstacles.Dispose();
            rightObstacles.Dispose();
            
            obstacleTree.Add(node);
            return obstacleTree.Length - 1;
        }
    }

    [BurstCompile]
    public void OnDestroy(ref SystemState state)
    {
        ObstacleCollection obstacleCollection = state.EntityManager.GetComponentData<ObstacleCollection>(state.SystemHandle);
        if (obstacleCollection.obstacles.IsCreated)
        {
            obstacleCollection.obstacles.Dispose();
        }
    }
}