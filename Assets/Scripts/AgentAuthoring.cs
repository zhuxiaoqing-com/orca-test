using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;
using UnityEngine;

public class AgentAuthoringAuthoring : MonoBehaviour
{
    public float radius;
    public float weight;
    public int maxNeighbors;
    public float neighborDist;
    public float timeHorizon;
    public float speed;
        
    private class AgentAuthoringBaker : Baker<AgentAuthoringAuthoring>
    {
        private static int agentID = 1;
        
        public override void Bake(AgentAuthoringAuthoring authoring)
        {
            Transform t = authoring.transform;
            float3 position = t.position;
                
            Entity entity = GetEntity(TransformUsageFlags.Dynamic);
            AddComponent(entity, new LocalTransform()
            {
                Position = position,
                Rotation = t.rotation,
                Scale = 1.0f
            });
            float2 targetPos = -position.xz;
            float2 v = math.normalizesafe(targetPos - position.xz) * authoring.speed;
            AddComponent(entity, new Agent()
            {
                id = ++agentID,
                
                position = position.xz,
                radius = authoring.radius,
                weight = authoring.weight,
                targetPos = targetPos,
                maxSpeed = authoring.speed,
                
                maxNeighbors = authoring.maxNeighbors,
                neighborDist = authoring.neighborDist,
                
                timeHorizon = authoring.timeHorizon,
                
                velocity = v,
                prefVelocity = v
            });
        }
    }
}