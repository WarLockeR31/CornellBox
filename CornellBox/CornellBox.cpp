#include <SFML/Graphics.hpp> 
#include <optional>
#include <vector>
#include <cstdint>
#include <algorithm>           

#include "Raytracer.h"         

int main()
{
    // Window
    unsigned int width  = 800;
    unsigned int height = 600;
    
    sf::RenderWindow window(
        sf::VideoMode({width, height}),
        "Cornell Box",
        sf::Style::Default,
        sf::State::Windowed
    );
    window.setVerticalSyncEnabled(true);

    SceneState scene;
    std::vector<std::uint8_t> pixels(height * width * 4);

    sf::Image   image({width, height}, sf::Color::Black);
    sf::Texture texture;
    texture.loadFromImage(image);       
    sf::Sprite  sprite(texture);

    auto renderScene = [&]()
    {
        const float aspect = static_cast<float>(width) / static_cast<float>(height);

        pixels.resize(width * height * 4);

        if (!g_causticsBuilt)
            buildCaustics(scene); 
        
        for (unsigned int y = 0; y < height; ++y)
        {
            for (unsigned int x = 0; x < width; ++x)
            {
                // Pixel coords
                float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(width);
                float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(height);
                v = 1.0f - v; 

                Ray  ray = makeCameraRay(u, v, aspect);
                Vec3 col = trace(scene, ray, 0);

                col.x = std::clamp(col.x, 0.0f, 1.0f);
                col.y = std::clamp(col.y, 0.0f, 1.0f);
                col.z = std::clamp(col.z, 0.0f, 1.0f);

                std::size_t idx = (y * width + x) * 4;
                pixels[idx + 0] = static_cast<std::uint8_t>(col.x * 255.0f + 0.5f); // R
                pixels[idx + 1] = static_cast<std::uint8_t>(col.y * 255.0f + 0.5f); // G
                pixels[idx + 2] = static_cast<std::uint8_t>(col.z * 255.0f + 0.5f); // B
                pixels[idx + 3] = 255;                                              // A
            }
        }
        
        image.resize({width, height}, pixels.data());
        texture.loadFromImage(image);
        sprite.setTexture(texture, true);

        const auto winSize = window.getSize();
        sprite.setScale(
            {static_cast<float>(winSize.x) / static_cast<float>(width),
            static_cast<float>(winSize.y) / static_cast<float>(height)}
        );
    };

    bool running   = true;
    bool needRedraw = true; 

    while (running && window.isOpen())
    {
        // Keyboard
        while (const std::optional event = window.pollEvent())
        {
            if (event->is<sf::Event::Closed>())
            {
                running = false;
                window.close();
            }
            else if (const auto* resized = event->getIf<sf::Event::Resized>())
            {
                width  = resized->size.x;
                height = resized->size.y;

                window.setView(sf::View(sf::FloatRect(
                    {0.f, 0.f},
                    {static_cast<float>(width),
                    static_cast<float>(height)}
                )));

                needRedraw = true;
            }
            else if (const auto* keyPressed = event->getIf<sf::Event::KeyPressed>())
            {
                using Key = sf::Keyboard::Key;

                switch (keyPressed->code)
                {
                    case Key::Escape:
                        running = false;
                        window.close();
                        break;
                    
                    // Caustics Toggle
                    case Key::C:
                        scene.causticsEnabled = !scene.causticsEnabled;
                        g_causticsBuilt = false; 
                        needRedraw = true;
                        break;

                    // Mirroring 
                    case Key::Num1:
                        scene.cubeMirror = !scene.cubeMirror;
                        needRedraw = true;
                        break;
                    case Key::Num2:
                        scene.sphereMirror = !scene.sphereMirror;
                        needRedraw = true;
                        break;
                    
                    // Glass 
                    case Key::Num3:
                        scene.cubeTransparent = !scene.cubeTransparent;
                        needRedraw = true;
                        g_causticsBuilt = false;
                        break;
                    case Key::Num4:
                        scene.sphereTransparent = !scene.sphereTransparent;
                        needRedraw = true;
                        g_causticsBuilt = false;
                        break;

                    // Mirroring 
                    case Key::Num5:
                        scene.cube2Mirror = !scene.cube2Mirror;
                        needRedraw = true;
                        break;
                    case Key::Num6:
                        scene.sphere2Mirror = !scene.sphere2Mirror;
                        needRedraw = true;
                        break;

                    // Glass 
                    case Key::Num7:
                        scene.cube2Transparent = !scene.cube2Transparent;
                        needRedraw = true;
                        g_causticsBuilt = false;
                        break;
                    case Key::Num8:
                        scene.sphere2Transparent = !scene.sphere2Transparent;
                        needRedraw = true;
                        g_causticsBuilt = false;
                        break;

                    // Mirror walls
                    case Key::M:
                        if (scene.mirrorWall < 0)
                            scene.mirrorWall = 0;
                        else if (scene.mirrorWall >= 5)
                            scene.mirrorWall = -1;
                        else
                            ++scene.mirrorWall;
                        needRedraw = true;
                        break;

                    // Second light
                    case Key::L:
                        scene.secondLightEnabled = !scene.secondLightEnabled;
                        needRedraw = true;
                        break;
                    case Key::Left:
                        scene.secondLightPos.x -= 0.2f;
                        needRedraw = true;
                        break;
                    case Key::Right:
                        scene.secondLightPos.x += 0.2f;
                        needRedraw = true;
                        break;
                    case Key::Up:
                        scene.secondLightPos.z -= 0.2f; 
                        needRedraw = true;
                        break;
                    case Key::Down:
                        scene.secondLightPos.z += 0.2f; 
                        needRedraw = true;
                        break;
                    case Key::PageUp:
                        scene.secondLightPos.y += 0.2f;
                        needRedraw = true;
                        break;
                    case Key::PageDown:
                        scene.secondLightPos.y -= 0.2f;
                        needRedraw = true;
                        break;

                    default:
                        break;
                }
            }
        }

        if (needRedraw)
        {
            renderScene();
            needRedraw = false;
        }

        window.clear(sf::Color::Black);
        window.draw(sprite);
        window.display();
    }

    return 0;
}