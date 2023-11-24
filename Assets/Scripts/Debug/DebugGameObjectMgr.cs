using UnityEngine;
using System.Collections.Generic;
using System;
using UnityEngine.Serialization;

// ReSharper disable once CheckNamespace
public class DebugGameObjectMgr : MonoBehaviour
{
    public DebugGameObject templateObj;
    
    public Dictionary<int, DebugGameObject> debugGameObjectMap = new Dictionary<int, DebugGameObject>();

    private static DebugGameObjectMgr instance = null;
    public static DebugGameObjectMgr Instance => instance;

    private void Awake()
    {
        instance = this;
    }

    private void OnDestroy()
    {
        instance = null;
    }
}