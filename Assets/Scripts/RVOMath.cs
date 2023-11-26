using System.Runtime.CompilerServices;
using Unity.Mathematics;

public static class RVOMath
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static float sqr(float scalar)
    {
        return scalar * scalar;
    }
    
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static float det(float2 vector1, float2 vector2)
    {
        return vector1.x * vector2.y - vector1.y * vector2.x;
    }
}