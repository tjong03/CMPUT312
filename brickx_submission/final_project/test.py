import asyncio
import moteus

async def main():
    transport = moteus.Fdcanusb("COM3")
    controller = moteus.Controller(id=1, transport=transport)

    print("Connecting to COM3...", flush=True)

    try:
        state = await asyncio.wait_for(
            controller.query(),
            timeout=3
        )
        print("Motor response:", state)

    except asyncio.TimeoutError:
        print("No response from motor 1")

    finally:
        transport.close()

asyncio.run(main())