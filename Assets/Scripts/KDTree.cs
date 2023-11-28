using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

public struct KDTree
{
    /// <summary>
    /// KDTree的节点
    /// </summary>
    private struct AgentTreeNode
    {
        /// <summary>
        /// 代理的开始索引
        /// </summary>
        internal int begin;
        /// <summary>
        /// 代理的结束索引
        /// </summary>
        internal int end;
        /// <summary>
        /// 左叶子节点的AgentTreeNode索引
        /// </summary>
        internal int left;
        /// <summary>
        /// 右叶子节点的AgentTreeNode索引
        /// </summary>
        internal int right;

        #region KDTree节点范围

        internal float maxX;
        internal float maxY;
        internal float minX;
        internal float minY;

        #endregion
    }
    
    /// <summary>
    /// 查找临近Agent时候的临近Agent信息
    /// </summary>
    public struct AgentNeighbor
    {
        /// <summary>
        /// 临近Agent组件
        /// </summary>
        public Agent agent;
        /// <summary>
        /// 临近Agent距离当前Agent的距离
        /// </summary>
        public float distanceSq;
    }
    
    /// <summary>
    /// KDTree叶子节点的最大尺寸
    /// </summary>
    private const int MAX_LEAF_SIZE = 10;
    
    /// <summary>
    /// 本帧的所有代理
    /// </summary>
    [ReadOnly] public NativeArray<Agent> agents;
    /// <summary>
    /// KDTree的所有节点
    /// </summary>
    [ReadOnly] private NativeArray<AgentTreeNode> agentTree;

    public void BuildAgentTree(ref NativeArray<Agent> agentsThisFrame)
    {
        agents = agentsThisFrame;
        int treeLength = 2 * agents.Length;
        agentTree = new NativeArray<AgentTreeNode>(treeLength, Allocator.TempJob);

        if (agents.Length != 0)
        {
            BuildAgentTreeRecursive(0, agents.Length, 0);
        }
    }

    public JobHandle Dispose(JobHandle jobHandle)
    {
        return agentTree.Dispose(jobHandle);
    }

    private void BuildAgentTreeRecursive(int begin, int end, int node)
    {
        AgentTreeNode treeNode = agentTree[node];
        treeNode.begin = begin;
        treeNode.end = end;
        treeNode.minX = treeNode.maxX = agents[begin].position.x;
        treeNode.minY = treeNode.maxY = agents[begin].position.y;
        for (int i = begin + 1; i < end; ++i)
        {
            treeNode.maxX = math.max(treeNode.maxX, agents[i].position.x);
            treeNode.minX = math.min(treeNode.minX, agents[i].position.x);
            treeNode.maxY = math.max(treeNode.maxY, agents[i].position.y);
            treeNode.minY = math.min(treeNode.minY, agents[i].position.y);
        }

        if (end - begin > MAX_LEAF_SIZE)
        {
            // 节点的宽度大于长度，就竖着划分；否则横着划分
            bool isVertical = treeNode.maxX - treeNode.minX > treeNode.maxY - treeNode.minY;
            // 取节点的中间值
            float splitValue = 0.5f * (isVertical ? treeNode.maxX + treeNode.minX : treeNode.maxY + treeNode.minY);

            int left = begin;
            int right = end;
            
            // 调整agents数组，找出所有比中间值小的Agent放到数组左边，找出所有比中间值大的Agent放到数组右边
            while (left < right)
            {
                // 数组左边应该要都小于中间值
                // 从数组左边开始找，找到大于等于中间值的Agent对应的索引
                while (left < right && (isVertical ? agents[left].position.x : agents[left].position.y) < splitValue)
                {
                    ++left;
                }
                
                // 数组右边应该要都大于中间值
                // 从数组右边开始找，找到小于中间值的Agent对应的索引
                while (right > left && (isVertical ? agents[right - 1].position.x : agents[right - 1].position.y) >= splitValue)
                {
                    --right;
                }
                
                // 将数组左边大于等于中间值的Agent，和数组右边小于中间值的Agent，进行交换
                // 保证左边的Agent一定小于中间值，右边的Agent一定大于等于中间值
                if (left < right)
                {
                    Agent tempAgent = agents[left];
                    agents[left] = agents[right - 1];
                    agents[right - 1] = tempAgent;
                    ++left;
                    --right;
                }
            }
            
            // KDTree当前节点左孩子管理的Agent数量
            int leftSize = left - begin;

            if (leftSize == 0)
            {
                ++leftSize;
                ++left;
            }

            treeNode.left = node + 1;
            treeNode.right = node + 2 * leftSize;
            agentTree[node] = treeNode;
            
            BuildAgentTreeRecursive(begin, left, treeNode.left);
            BuildAgentTreeRecursive(left, end, treeNode.right);
        }
        else
        {
            agentTree[node] = treeNode;
        }
    }

    public void QueryNeighborsRecursive(Agent agent, ref float rangeSq, int node, ref NativeList<AgentNeighbor> neighbors)
    {
        AgentTreeNode treeNode = agentTree[node];
        // 如果遍历到叶子节点了，那就把所有Agent都加到neighbors里吧
        if (treeNode.end - treeNode.begin <= MAX_LEAF_SIZE)
        {
            for (int i = treeNode.begin; i < treeNode.end; ++i)
            {
                InsertAgentNeighor(agent, agents[i], ref rangeSq, ref neighbors);
            }
        }
        else
        {
            // 计算agent的位置到左、右子节点包围框的距离，如果在包围框内则为0
            float distSqLeft = RVOMath.sqr(math.max(0.0f, agentTree[treeNode.left].minX - agent.position.x)) +
                               RVOMath.sqr(math.max(0.0f, agent.position.x - agentTree[treeNode.left].maxX)) +
                               RVOMath.sqr(math.max(0.0f, agentTree[treeNode.left].minY - agent.position.y)) +
                               RVOMath.sqr(math.max(0.0f, agent.position.y - agentTree[treeNode.left].maxY));
            float distSqRight = RVOMath.sqr(math.max(0.0f, agentTree[treeNode.right].minX - agent.position.x)) +
                                RVOMath.sqr(math.max(0.0f, agent.position.x - agentTree[treeNode.right].maxX)) +
                                RVOMath.sqr(math.max(0.0f, agentTree[treeNode.right].minY - agent.position.y)) +
                                RVOMath.sqr(math.max(0.0f, agent.position.y - agentTree[treeNode.right].maxY));
            
            // 如果agent离左边包围框更近
            if (distSqLeft < distSqRight)
            {
                // 如果左边离agent的距离小于rangeSq
                if (distSqLeft < rangeSq)
                {
                    QueryNeighborsRecursive(agent, ref rangeSq, treeNode.left, ref neighbors);
                    // 如果右边离agent的距离也小于rangeSq
                    if (distSqRight < rangeSq)
                    {
                        QueryNeighborsRecursive(agent, ref rangeSq, treeNode.right, ref neighbors);
                    }
                }
            }
            // 如果agent离右边包围框更近
            else
            {
                // 如果右边离agent的距离小于rangeSq
                if (distSqRight < rangeSq)
                {
                    QueryNeighborsRecursive(agent, ref rangeSq, treeNode.right, ref neighbors);
                    
                    // 如果左边离agent的距离也小于rangeSq
                    if (distSqLeft < rangeSq)
                    {
                        QueryNeighborsRecursive(agent, ref rangeSq, treeNode.left, ref neighbors);
                    }
                }
            }
        }
    }

    public void InsertAgentNeighor(Agent self, Agent other, ref float rangeSq, ref NativeList<AgentNeighbor> neighbors)
    {
        if (self.id != other.id)
        {
            // 两个Agent之间的距离
            float distSq = math.lengthsq(self.position - other.position);
            
            // 如果两个Agent之间的距离小于范围阈值
            if (distSq < rangeSq)
            {
                // 如果要查找的Neighbor数量还没有达到最大值，则直接加入neighbors列表
                if (neighbors.Length < self.maxNeighbors)
                {
                    neighbors.Add(new AgentNeighbor()
                    {
                        agent = other,
                        distanceSq = distSq
                    });
                }
                
                // 新的Neighber要插入的位置（倒着遍历）
                int i = neighbors.Length - 1;
                
                // 保证插入后的neighbors列表按distanceSq从小到大排序
                while (i != 0 && distSq < neighbors[i - 1].distanceSq)
                {
                    neighbors[i] = neighbors[i - 1];
                    --i;
                }
                neighbors[i] = new AgentNeighbor()
                {
                    agent = other,
                    distanceSq = distSq
                };
                
                // 如果neighbors列表已经满了，那么更新范围阈值rangeSq
                // 也就是说rangeSq其实并不需要那么大
                if (neighbors.Length == self.maxNeighbors)
                {
                    rangeSq = neighbors[neighbors.Length - 1].distanceSq;
                }
            }
        }
    }
}