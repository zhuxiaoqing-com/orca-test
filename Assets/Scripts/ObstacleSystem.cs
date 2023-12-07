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
        
        // 构建静态障碍物的KDTree
        NativeArray<int> obstaclesIndices = new NativeArray<int>(obstaclesList.Length, Allocator.Temp);
        for (int i = 0; i < obstaclesList.Length; ++i)
        {
            obstaclesIndices[i] = i;
        }
        BuildObstacleTreeRecursive(ref obstaclesList, ref obstacleCollection.obstacleTree, in obstaclesIndices);
        obstaclesIndices.Dispose();
    }
    
    private int BuildObstacleTreeRecursive(ref NativeList<Obstacle> obstacles, ref NativeList<ObstacleTreeNode> obstacleTree, in NativeArray<int> obstaclesIndices)
    {
        if (obstaclesIndices.Length == 0)
        {
            return -1;
        }

        ObstacleTreeNode node = new ObstacleTreeNode();

        int optimalSplit = 0;
        // 最优索引optimalSplit的障碍物，左边的其他障碍物数量
        int minLeft = obstaclesIndices.Length;
        // 最优索引optimalSplit的障碍物，右边的其他障碍物数量
        int minRight = obstaclesIndices.Length;

        for (int i = 0; i < obstaclesIndices.Length; ++i)
        {
            int leftSize = 0;
            int rightSize = 0;

            int indexI = obstaclesIndices[i];
            
            // 障碍物I1
            Obstacle obstacleI1 = obstacles[indexI];
            // 障碍物I2
            Obstacle obstacleI2 = obstacles[obstacleI1.nextIndex];

            for (int j = 0; j < obstaclesIndices.Length; ++j)
            {
                if (i == j)
                {
                    continue;
                }

                int indexJ = obstaclesIndices[j];
                
                // 障碍物J1
                Obstacle obstacleJ1 = obstacles[indexJ];
                // 障碍物J2
                Obstacle obstacleJ2 = obstacles[obstacleJ1.nextIndex];
                
                // J1是否在线段I1-I2左边
                float j1LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                // J2是否在线段I1-I2左边
                float j2LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);

                if (j1LeftOfI >= -math.EPSILON && j2LeftOfI >= -math.EPSILON)
                {
                    // J1和J2都在线段I1-I2左边
                    ++leftSize;
                }
                else if (j1LeftOfI <= math.EPSILON && j2LeftOfI <= math.EPSILON)
                {
                    // J1和J2都在线段I1-I2右边
                    ++rightSize;
                }
                else
                {
                    // J1和J2在线段I1-I2的两边
                    // （leftSize和rightSize都加，是因为这种情况要新增Obstacle）
                    ++leftSize;
                    ++rightSize;
                }
                // 如果线段I1-I2左边或者右边的障碍物数量，已经大于最小值，说明这条线段I1-I2不是最优，直接break，没必要继续遍历
                if (new FloatPair(math.max(leftSize, rightSize), math.min(leftSize, rightSize))
                    >=
                    new FloatPair(math.max(minLeft, minRight), math.min(minLeft, minRight)))
                {
                    break;
                }
            }
            
            // 如果线段I1-I2左边或者右边的障碍物数量，小于最小值，说明这条线段I1-I2更优，更能将所有障碍平均分到左右两边
            if (new FloatPair(math.max(leftSize, rightSize), math.min(leftSize, rightSize))
                <
                new FloatPair(math.max(minLeft, minRight), math.min(minLeft, minRight)))
            {
                minLeft = leftSize;
                minRight = rightSize;
                // 记录i为最优划分障碍物，用来当作KDTree划分左右子节点的参考
                optimalSplit = i;
            }
        }

        {
            // 左节点所有障碍物的数组
            NativeArray<int> leftObstacles = new NativeArray<int>(minLeft, Allocator.Temp);
            for (int n = 0; n < minLeft; ++n)
            {
                leftObstacles[n] = -1;
            }
            // 右节点所有障碍物的数组
            NativeArray<int> rightObstacles = new NativeArray<int>(minRight, Allocator.Temp);
            for (int n = 0; n < minRight; ++n)
            {
                rightObstacles[n] = -1;
            }
            
            // 左节点计数，当前往数组里添加到第几个障碍物
            int leftCounter = 0;
            // 右节点计数，当前往数组里添加到第几个障碍物
            int rightCounter = 0;
            // 当前用来区分左右节点的障碍物
            int i = optimalSplit;
            
            // 当前用来区分左右节点的障碍物在obstalces列表里的索引
            int indexI = obstaclesIndices[i];
            
            // 当前用来用来区分左右节点的线段的端点I1
            Obstacle obstacleI1 = obstacles[indexI];
            // 当前用来用来区分左右节点的线段的端点I2
            Obstacle obstacleI2 = obstacles[obstacleI1.nextIndex];

            for (int j = 0; j < obstaclesIndices.Length; ++j)
            {
                if (i == j)
                {
                    continue;
                }

                int indexJ1 = obstaclesIndices[j];
                
                // 遍历到的线段的端点J1
                Obstacle obstacleJ1 = obstacles[indexJ1];
                // 遍历到的线段的端点J2
                Obstacle obstacleJ2 = obstacles[obstacleJ1.nextIndex];
                
                // J1是否在线段I1-I2左边
                float j1LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ1.point);
                // J2是否在线段I1-I2左边
                float j2LeftOfI = RVOMath.leftOf(obstacleI1.point, obstacleI2.point, obstacleJ2.point);
                
                if (j1LeftOfI >= -math.EPSILON && j2LeftOfI >= -math.EPSILON)
                {
                    // J1和J2都在线段I1-I2左边
                    leftObstacles[leftCounter++] = indexJ1;
                }
                else if (j1LeftOfI <= math.EPSILON && j2LeftOfI <= math.EPSILON)
                {
                    // J1和J2都在线段I1-I2右边
                    leftObstacles[rightCounter++] = indexJ1;
                }
                else
                {
                    // J1和J2在线段I1-I2的两边，则新建一个名为New的障碍物，重新组成J1-New线段和New-J2线段
                    
                    // 平移J1-J2为新的线段J1'-J2'，使J2'和I1重合，且J1-J2平行于J1'-J2'；
                    // t等于【J1到I1-I2的距离】除以【J1'到I1-I2的距离】
                    // 根据三角形相似原理，t就是新的障碍物在J1-J2上的插值比值
                    float t = RVOMath.det(obstacleI2.point - obstacleI1.point, obstacleJ1.point - obstacleI1.point) /
                              RVOMath.det(obstacleI2.point - obstacleI1.point, obstacleJ1.point - obstacleJ2.point);
                    // 在J1-J2上的插值出新的障碍物的位置
                    float2 splitPoint = obstacleJ1.point + t * (obstacleJ2.point - obstacleJ1.point);
                    
                    int indexJ2 = obstacleJ1.nextIndex;
                    int indexNew = obstacles.Length;
                    // 初始化名为New的新障碍物
                    Obstacle newObstacle = new Obstacle()
                    {
                        point = splitPoint,
                        prevIndex = indexJ1,
                        nextIndex = indexJ2,
                        convex = true,
                        direction = obstacleJ1.direction,
                        id = indexNew
                    };
                    obstacles.Add(newObstacle);
                    
                    // 重新赋值J1和J2的next和prev
                    obstacleJ1.nextIndex = indexNew;
                    obstacles[indexJ1] = obstacleJ1;

                    obstacleJ2.prevIndex = indexNew;
                    obstacles[indexJ2] = obstacleJ2;
                    
                    // 如果J1在I1-I2的左边，也就是说J2在I1-I2的右边
                    if (j1LeftOfI > 0.0f)
                    {
                        leftObstacles[leftCounter++] = indexJ1;
                        rightObstacles[rightCounter++] = indexNew;
                    }
                    // 如果J1在I1-I2的右边，也就是说J2在I1-I2的左边
                    else
                    {
                        rightObstacles[rightCounter++] = indexJ1;
                        leftObstacles[leftCounter++] = indexNew;
                    }
                }
            }
            
            // 当前KDTree的节点的障碍物索引，就是区分左右节点的障碍物的索引
            node.obstacleIndex = indexI;
            // 递归生成左右子树
            node.left = BuildObstacleTreeRecursive(ref obstacles, ref obstacleTree, in leftObstacles);
            node.right = BuildObstacleTreeRecursive(ref obstacles, ref obstacleTree, in rightObstacles);

            leftObstacles.Dispose();
            rightObstacles.Dispose();
            
            // 返回当前KDTree节点的索引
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