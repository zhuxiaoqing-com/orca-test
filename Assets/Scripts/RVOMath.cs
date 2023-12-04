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
    
    /// <summary>
    /// c是否在线段ab的左边
    /// </summary>
    /// <param name="a">线段端点a</param>
    /// <param name="b">线段端点b</param>
    /// <param name="c">点c</param>
    /// <returns>返回值大于0，则c在线段ab的左边</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static float leftOf(float2 a, float2 b, float2 c)
    {
        return det(a - c, b - a);
    }
}