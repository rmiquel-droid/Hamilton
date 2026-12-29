using UnityEngine;

namespace Hamilton
{
    // A small white ring with a dot, drawn in code for the app bar button until the mod has real art.
    public static class AppIcon
    {
        public static Texture2D Create()
        {
            const int size = 32;
            var texture = new Texture2D(size, size, TextureFormat.RGBA32, false);
            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    float dx = x - 15.5f, dy = y - 15.5f;
                    float r = Mathf.Sqrt(dx * dx + dy * dy);
                    bool ring = r >= 12f && r <= 14.5f;
                    bool dot = r <= 4f;
                    texture.SetPixel(x, y, ring || dot ? Color.white : Color.clear);
                }
            }
            texture.Apply();
            return texture;
        }
    }
}
