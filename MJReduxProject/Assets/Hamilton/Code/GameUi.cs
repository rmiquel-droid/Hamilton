using UitkForKsp2.API;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace Hamilton
{
    // Shared pieces that give every Hamilton window the game's look.
    // Adapted from the Alarmy mod's GameUi.
    internal static class GameUi
    {
        // The dark panel with notched corners that holds a window's content.
        public static InvertedCornerBox Body()
        {
            var body = new InvertedCornerBox
            {
                BorderThickness = 1,
                NotchSize = 5,
                BorderColor = new Color32(0x74, 0x76, 0x80, 255),
                BackgroundColor = new Color32(0x1b, 0x1e, 0x24, 255)
            };
            body.AddToClassList("oab-window-body");
            return body;
        }

        public static Button ActionButton(string text, System.Action onClick)
        {
            var button = new Button { text = text };
            button.AddToClassList("oab-window-action-button");
            if (onClick != null) button.clicked += onClick;
            return button;
        }

        // A checkbox sized to the text. The label colour is fixed: the game's style otherwise greys it after unchecking.
        public static Toggle CheckBox(string text, bool value)
        {
            var toggle = new Toggle(text) { value = value };
            toggle.labelElement.style.color = Color.white;
            toggle.labelElement.style.fontSize = 12;
            var mark = toggle.Q(className: "unity-toggle__checkmark");
            if (mark != null)
            {
                mark.style.width = mark.style.height = 13;
                mark.style.minWidth = mark.style.minHeight = 13;
                mark.style.flexGrow = 0;
            }
            return toggle;
        }

        // A label with a short text field at the right.
        public static VisualElement InputRow(string text, string value, out Label label, out TextField field)
        {
            var row = new VisualElement();
            row.style.flexDirection = FlexDirection.Row;
            row.style.alignItems = Align.Center;
            label = new Label(text);
            label.style.fontSize = 12;
            label.style.flexGrow = 1;
            field = new TextField { value = value };
            field.style.width = 90;
            row.Add(label);
            row.Add(field);
            return row;
        }

        // Accepts a decimal comma as well as a point.
        public static bool TryParse(string text, out double value) =>
            double.TryParse(text.Trim().Replace(',', '.'), System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture, out value);

        // Marks the chosen tab by its background: a changed text colour gets overridden by the game's style.
        public static void Highlight(Button button, bool on) =>
            button.style.backgroundColor = on ? new StyleColor(new Color32(0x3a, 0x55, 0x88, 255)) : new StyleColor(StyleKeyword.Null);

        // A row of equal-width buttons.
        public static VisualElement ButtonRow(params Button[] buttons)
        {
            var row = new VisualElement();
            row.style.flexDirection = FlexDirection.Row;
            foreach (var button in buttons)
            {
                button.style.flexGrow = 1;
                row.Add(button);
            }
            return row;
        }

        // A label whose text wraps onto more lines instead of running past the window edge.
        public static Label WrappedLabel(string text = "")
        {
            var label = new Label(text);
            label.style.whiteSpace = WhiteSpace.Normal;
            label.style.fontSize = 12;
            return label;
        }

        // One compact "label ....... value" line. Returns the value label so the caller can update it.
        public static Label ValueRow(VisualElement parent, string name)
        {
            var row = new VisualElement();
            row.style.flexDirection = FlexDirection.Row;
            row.style.justifyContent = Justify.SpaceBetween;
            row.style.marginTop = row.style.marginBottom = 0;

            var key = new Label(name);
            key.style.color = new Color(0.65f, 0.68f, 0.75f, 1f);
            key.style.fontSize = 12;
            key.style.marginTop = key.style.marginBottom = 1;
            row.Add(key);

            var value = new Label("-");
            value.style.fontSize = 12;
            value.style.unityTextAlign = TextAnchor.MiddleRight;
            value.style.marginTop = value.style.marginBottom = 1;
            row.Add(value);

            parent.Add(row);
            return value;
        }

        // Gives the buttons and dropdowns under an element a fixed small height. The game's own heights are taller
        // than a row, so rows of them overlap.
        public static void Compact(VisualElement root)
        {
            root.Query<Button>().ForEach(Shrink);
            root.Query<DropdownField>().ForEach(dropdown =>
            {
                Shrink(dropdown);
                var input = dropdown.Q(className: "unity-base-field__input");
                if (input != null) Shrink(input);
            });
        }

        private static void Shrink(VisualElement element)
        {
            element.style.height = element.style.minHeight = element.style.maxHeight = 24;
            element.style.marginTop = element.style.marginBottom = 2;
            element.style.paddingTop = element.style.paddingBottom = 0;
            element.style.flexShrink = 0;
        }

        // Puts the window on screen, where it was last left (centered the first time) and movable by its title bar.
        public static GameObject Show(AppShell shell, string windowId)
        {
            var options = WindowOptions.Default;
            options.WindowId = windowId;
            var move = MoveOptions.Default;
            move.HandleElementName = "header";
            options.MoveOptions = move;

            WindowMemory.Apply(shell, windowId);
            return Window.Create(options, shell).gameObject;
        }
    }
}
